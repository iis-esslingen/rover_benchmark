"""Trajectory I/O utilities for ROVER ground truth and SLAM outputs.

Supports:
- TUM format (``timestamp tx ty tz qx qy qz qw``, whitespace- or comma-separated)
- Position-only format (``timestamp tx ty tz``, e.g. raw total-station prism GT)
- EuRoC CSV format (nanosecond timestamps automatically converted to seconds)
"""

from __future__ import annotations

from pathlib import Path
from typing import Union

import numpy as np

PathLike = Union[str, Path]


def _parse_numeric_rows(filepath: Path) -> np.ndarray:
    """Read numeric trajectory rows, skipping comments and header lines."""
    rows: list[list[float]] = []
    with filepath.open("r", encoding="utf-8") as handle:
        for raw_line in handle:
            line = raw_line.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.replace(",", " ").split()
            try:
                values = [float(p) for p in parts]
            except ValueError:
                # Skip header lines such as "#timestamp [ns], p_RS_R_x [m], ..."
                continue
            rows.append(values)

    if not rows:
        raise ValueError(f"No valid trajectory rows found in {filepath}")

    n_cols = len(rows[0])
    if any(len(r) != n_cols for r in rows):
        raise ValueError(f"Inconsistent column counts in trajectory file {filepath}")

    return np.asarray(rows, dtype=np.float64)


def _normalize_timestamps(timestamps: np.ndarray) -> np.ndarray:
    """Convert nanosecond timestamps (e.g. EuRoC) to seconds if detected."""
    ts = np.asarray(timestamps, dtype=np.float64).copy()
    if ts.size > 0 and np.median(np.abs(ts)) > 1e14:
        ts *= 1e-9
    return ts


def load_trajectory(
    filepath: PathLike,
    file_format: str = "auto",
):
    """Load a trajectory file into an ``evo.core.trajectory.PoseTrajectory3D``.

    Args:
        filepath: Path to the trajectory file (`.txt` or `.csv`).
        file_format: One of ``"auto"``, ``"tum"``, ``"euroc"``, or ``"xyz"``.
            In ``"auto"`` mode, the parser handles 4-column position-only files,
            8-column TUM files (space- or comma-separated), and EuRoC CSV files
            (automatically converting nanosecond timestamps to seconds).

    Returns:
        An ``evo.core.trajectory.PoseTrajectory3D`` instance.
    """
    from evo.core.trajectory import PoseTrajectory3D
    from evo.tools import file_interface

    path = Path(filepath)
    if not path.is_file():
        raise FileNotFoundError(f"Trajectory file not found: {path}")

    fmt = file_format.strip().lower()
    if fmt == "tum":
        return file_interface.read_tum_trajectory_file(str(path))
    if fmt == "euroc":
        return file_interface.read_euroc_csv_trajectory(str(path))
    if fmt not in {"auto", "xyz"}:
        raise ValueError(f"Unsupported file_format '{file_format}'. Use 'auto', 'tum', 'euroc', or 'xyz'.")

    data = _parse_numeric_rows(path)
    timestamps = _normalize_timestamps(data[:, 0])
    positions = data[:, 1:4]
    n_cols = data.shape[1]

    if fmt == "xyz" or n_cols == 4:
        # Position-only ground truth (no orientation): pad with identity quaternion [w, x, y, z]
        quats_wxyz = np.zeros((len(timestamps), 4), dtype=np.float64)
        quats_wxyz[:, 0] = 1.0
    elif n_cols == 8:
        # TUM format: timestamp tx ty tz qx qy qz qw -> evo expects wxyz
        quats_xyzw = data[:, 4:8]
        quats_wxyz = quats_xyzw[:, [3, 0, 1, 2]]
    elif n_cols >= 8:
        # EuRoC state estimate / GT format: timestamp, px, py, pz, qw, qx, qy, qz, ...
        quats_wxyz = data[:, 4:8]
    else:
        raise ValueError(
            f"Unsupported column count ({n_cols}) in {path}. Expected 4 (xyz), 8 (TUM), or >=8 (EuRoC)."
        )

    # Ensure finite, unit-norm quaternions (ground truth often has dummy or zero rows)
    norms = np.linalg.norm(quats_wxyz, axis=1)
    bad = ~np.isfinite(norms) | (norms == 0.0)
    if np.any(bad):
        quats_wxyz[bad] = np.array([1.0, 0.0, 0.0, 0.0])
        norms[bad] = 1.0
    quats_wxyz = quats_wxyz / norms[:, np.newaxis]

    return PoseTrajectory3D(
        positions_xyz=positions,
        orientations_quat_wxyz=quats_wxyz,
        timestamps=timestamps,
    )


def save_tum_trajectory(trajectory, filepath: PathLike) -> Path:
    """Write an ``evo`` PoseTrajectory3D to disk in TUM format."""
    from evo.tools import file_interface

    path = Path(filepath)
    path.parent.mkdir(parents=True, exist_ok=True)
    file_interface.write_tum_trajectory_file(str(path), trajectory)
    return path


def interpolate_ground_truth_positions(
    gt_trajectory,
    target_timestamps: np.ndarray,
):
    """Linearly interpolate position-only ground truth onto ``target_timestamps``.

    Only timestamps within the ``[gt_start, gt_end]`` range are retained to avoid
    extrapolation artifacts.

    Args:
        gt_trajectory: Reference ``PoseTrajectory3D`` (positions only are used).
        target_timestamps: 1D array of query timestamps in seconds.

    Returns:
        A new ``PoseTrajectory3D`` with linearly interpolated positions and
        identity quaternions at the overlapping timestamps.
    """
    from evo.core.trajectory import PoseTrajectory3D

    gt_ts = np.asarray(gt_trajectory.timestamps, dtype=np.float64)
    gt_xyz = np.asarray(gt_trajectory.positions_xyz, dtype=np.float64)
    order = np.argsort(gt_ts)
    gt_ts = gt_ts[order]
    gt_xyz = gt_xyz[order]

    query_ts = np.asarray(target_timestamps, dtype=np.float64)
    in_bounds = (query_ts >= gt_ts[0]) & (query_ts <= gt_ts[-1])
    query_ts = query_ts[in_bounds]
    if query_ts.size == 0:
        raise ValueError("No overlap between estimated timestamps and ground-truth time range.")

    interp_xyz = np.column_stack(
        [np.interp(query_ts, gt_ts, gt_xyz[:, axis]) for axis in range(3)]
    )
    quats_wxyz = np.zeros((len(query_ts), 4), dtype=np.float64)
    quats_wxyz[:, 0] = 1.0

    return PoseTrajectory3D(
        positions_xyz=interp_xyz,
        orientations_quat_wxyz=quats_wxyz,
        timestamps=query_ts,
    )
