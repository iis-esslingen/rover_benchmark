"""Camera-to-UGV-rotation-axis extrinsic calibrations and trajectory transformations for ROVER.

In the ROVER platform, cameras are mounted at the front of the UGV while the
ground-truth tracking prism sits on the UGV's rotation axis. When the UGV
rotates in place (e.g., 360°), a front-mounted camera traces a circle around
the rotation axis, introducing a lever-arm offset in the estimated SLAM
trajectory. Before comparing against ground truth, each estimated camera-frame
pose is transformed to the UGV's rotation axis using the sensor calibration.
"""

from __future__ import annotations

from typing import Union

import numpy as np
from scipy.spatial.transform import Rotation

# 4x4 homogeneous calibration matrices from eval.ipynb (ROVER rig)
CALIB_D435I = np.array(
    [
        [-0.01380329, -0.00268973, 0.99990111, 0.39264867],
        [-0.99970536, 0.02000557, -0.01374677, 0.18976477],
        [-0.01996661, -0.99979625, -0.00296508, -0.20649762],
        [0.00000000, 0.00000000, 0.00000000, 1.00000000],
    ],
    dtype=np.float64,
)

CALIB_T265 = np.array(
    [
        [-0.00232480, -0.03687035, 0.99931735, 0.39625852],
        [-0.99999419, -0.00240487, -0.00241510, -0.06114190],
        [0.00249228, -0.99931716, -0.03686454, -0.19348678],
        [0.00000000, 0.00000000, 0.00000000, 1.00000000],
    ],
    dtype=np.float64,
)

CALIB_PI_CAM_02 = np.array(
    [
        [0.00219472, -0.02176766, 0.99976065, 0.40885603],
        [-0.99994205, -0.01058437, 0.00196467, -0.00317690],
        [0.01053907, -0.99970703, -0.02178963, -0.19978403],
        [0.00000000, 0.00000000, 0.00000000, 1.00000000],
    ],
    dtype=np.float64,
)

CAMERA_CALIBRATIONS: dict[str, np.ndarray] = {
    "d435i": CALIB_D435I,
    "t265": CALIB_T265,
    "pi_cam_02": CALIB_PI_CAM_02,
}

_CAMERA_ALIASES: dict[str, str] = {
    "d435i": "d435i",
    "realsense_d435i": "d435i",
    "t265": "t265",
    "realsense_t265": "t265",
    "pi_cam_02": "pi_cam_02",
    "pi-cam-02": "pi_cam_02",
    "pi02": "pi_cam_02",
    "picam": "pi_cam_02",
    "picam02": "pi_cam_02",
}

DEFAULT_YAW_OFFSET_DEG = 90.0


def normalize_camera_name(camera: str) -> str:
    """Normalize a camera name or alias to its canonical key."""
    key = camera.strip().lower()
    if key not in _CAMERA_ALIASES:
        supported = ", ".join(sorted(CAMERA_CALIBRATIONS.keys()))
        raise ValueError(f"Unknown camera '{camera}'. Supported cameras: {supported}")
    return _CAMERA_ALIASES[key]


def get_calibration_matrix(camera: Union[str, np.ndarray]) -> np.ndarray:
    """Return a 4x4 calibration matrix for a camera name or validate a custom array."""
    if isinstance(camera, np.ndarray):
        if camera.shape != (4, 4):
            raise ValueError(f"Calibration matrix must have shape (4, 4), got {camera.shape}")
        return camera.astype(np.float64, copy=True)

    canonical = normalize_camera_name(camera)
    return CAMERA_CALIBRATIONS[canonical].copy()


def transform_poses(
    positions_xyz: np.ndarray,
    orientations_quat_xyzw: np.ndarray,
    calibration_matrix: np.ndarray,
    yaw_offset_deg: float = DEFAULT_YAW_OFFSET_DEG,
) -> tuple[np.ndarray, np.ndarray]:
    """Transform front-mounted camera-frame poses to the UGV rotation axis.

    Matches the calibration transformation from the ROVER evaluation notebook:
    for each pose ``(p, q)``, computes:

        R_adj = R(q) * R_calib * R_z(yaw_offset_deg)
        p_adj = p + R_adj * t_calib

    Poses with zero-norm or non-finite quaternions keep their original position
    and receive the identity quaternion ``[0, 0, 0, 1]`` (xyzw).

    Args:
        positions_xyz: Array of shape ``(N, 3)`` with ``[tx, ty, tz]``.
        orientations_quat_xyzw: Array of shape ``(N, 4)`` with ``[qx, qy, qz, qw]``.
        calibration_matrix: 4x4 homogeneous calibration matrix.
        yaw_offset_deg: Additional yaw rotation in degrees around the z-axis
            (default: ``90.0``, matching the ROVER benchmark setup).

    Returns:
        Tuple ``(adjusted_positions_xyz, adjusted_orientations_quat_xyzw)``.
    """
    positions = np.asarray(positions_xyz, dtype=np.float64)
    quats = np.asarray(orientations_quat_xyzw, dtype=np.float64)

    if positions.ndim != 2 or positions.shape[1] != 3:
        raise ValueError(f"positions_xyz must have shape (N, 3), got {positions.shape}")
    if quats.ndim != 2 or quats.shape[1] != 4:
        raise ValueError(f"orientations_quat_xyzw must have shape (N, 4), got {quats.shape}")
    if len(positions) != len(quats):
        raise ValueError("positions_xyz and orientations_quat_xyzw must have the same length")

    calib = get_calibration_matrix(calibration_matrix)
    calib_rot = Rotation.from_matrix(calib[:3, :3])
    translation_vec = calib[:3, 3]
    yaw_rot = Rotation.from_euler("z", yaw_offset_deg, degrees=True)
    right_rot = calib_rot * yaw_rot

    adjusted_positions = positions.copy()
    adjusted_quats = np.zeros_like(quats)
    adjusted_quats[:, 3] = 1.0  # identity quaternion [0, 0, 0, 1]

    norms = np.linalg.norm(quats, axis=1)
    valid_mask = np.isfinite(norms) & (norms > 0.0) & np.all(np.isfinite(quats), axis=1)

    if np.any(valid_mask):
        normalized_quats = quats[valid_mask] / norms[valid_mask, np.newaxis]
        pose_rots = Rotation.from_quat(normalized_quats)
        adj_rots = pose_rots * right_rot
        rotated_translations = adj_rots.apply(translation_vec)
        adjusted_positions[valid_mask] = positions[valid_mask] + rotated_translations
        adjusted_quats[valid_mask] = adj_rots.as_quat()

    return adjusted_positions, adjusted_quats


def transform_trajectory(
    trajectory,
    camera: Union[str, np.ndarray],
    yaw_offset_deg: float = DEFAULT_YAW_OFFSET_DEG,
):
    """Apply the ROVER camera-to-rotation-axis calibration to an ``evo`` PoseTrajectory3D.

    Args:
        trajectory: An ``evo.core.trajectory.PoseTrajectory3D`` instance.
        camera: Camera name (``"d435i"``, ``"t265"``, ``"pi_cam_02"``) or a 4x4 matrix.
        yaw_offset_deg: Yaw offset in degrees around z (default: ``90.0``).

    Returns:
        A new ``PoseTrajectory3D`` transformed to the UGV's rotation axis.
    """
    from evo.core.trajectory import PoseTrajectory3D

    calib = get_calibration_matrix(camera)
    # evo stores quaternions as wxyz; scipy uses xyzw
    quats_wxyz = np.asarray(trajectory.orientations_quat_wxyz, dtype=np.float64)
    quats_xyzw = quats_wxyz[:, [1, 2, 3, 0]]

    adj_positions, adj_quats_xyzw = transform_poses(
        positions_xyz=np.asarray(trajectory.positions_xyz, dtype=np.float64),
        orientations_quat_xyzw=quats_xyzw,
        calibration_matrix=calib,
        yaw_offset_deg=yaw_offset_deg,
    )

    adj_quats_wxyz = adj_quats_xyzw[:, [3, 0, 1, 2]]
    return PoseTrajectory3D(
        positions_xyz=adj_positions,
        orientations_quat_wxyz=adj_quats_wxyz,
        timestamps=np.asarray(trajectory.timestamps, dtype=np.float64).copy(),
    )
