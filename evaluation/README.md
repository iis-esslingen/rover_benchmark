# rover-eval

Lightweight Python utility library for evaluating Visual / Visual-Inertial SLAM trajectories on the [ROVER Visual SLAM Benchmark](https://github.com/iis-esslingen/rover_benchmark) using the [`evo`](https://github.com/michaelgrupp/evo) Python API (no subprocess calls).

## Features

- **Position-only ground truth**: Uses `evo.core.metrics.PoseRelation.point_distance` for both APE and RPE because ROVER total-station ground truth provides 3D positions (at the tracking prism aligned with the UGV's rotation axis) without orientation.
- **Camera-to-rotation-axis calibration**: Built-in ROVER extrinsic calibrations for `d435i`, `t265`, and `pi_cam_02` (plus custom 4x4 matrices) to transform estimated trajectories from the front-mounted camera frames to the UGV's rotation axis before evaluation, compensating for the lever-arm offset during in-place rotations.
- **Modality-aware alignment**: Automatically selects **Sim(3)** (`align=True, correct_scale=True`) for monocular visual-only runs and **SE(3)** (`align=True, correct_scale=False`) for metric modalities (`mono-inertial`, `stereo`, `stereo-inertial`, `rgbd`, `rgbd-inertial`).
- **Supported ROVER SLAM algorithms**:
  - **ORB-SLAM3** (`orb_slam3`)
  - **Open-VINS** (`open_vins`)
  - **DROID-SLAM** (`droid_slam`)
  - **DPV-SLAM** (`dpv_slam`)
  - **VINS-Fusion** (`vins_fusion`)
  - **SVO-Pro** (`svo_pro`)
- **Flexible trajectory I/O**: Reads TUM `.txt`/`.csv`, position-only (`t x y z`), and EuRoC CSV (with automatic nanosecond-to-second conversion).

## Installation

```bash
pip install -e .
# With plotting support:
pip install -e ".[plot]"
```

## Quick Start (Python API)

### Evaluate a single trajectory

```python
from rover_eval import evaluate_trajectory

# Example: DROID-SLAM monocular on D435i (Sim(3) alignment + D435i calibration)
res = evaluate_trajectory(
    gt="/path/to/groundtruth.txt",
    est="/path/to/d435i_mono_slam_trajectory.txt",
    algorithm="droid-slam",
    modality="mono",
    camera="d435i",
    compute_rpe=True,          # optional RPE (default: 1 m, all pairs)
    save_ape_zip="ape.zip",    # optional evo-compatible .zip archive
    plot_path="ape_xy.png",    # optional 2D trajectory plot
)

print(f"Alignment: {res.alignment}")
print(f"APE RMSE:  {res.ape_rmse:.4f} m")
print(f"RPE RMSE:  {res.rpe_rmse:.4f} m")
```

### Example: Metric modality (SE(3) alignment)

```python
# Open-VINS stereo-inertial on T265 (SE(3) alignment + T265 calibration)
res = evaluate_trajectory(
    gt="/path/to/ground_truth_interp.csv",
    est="/path/to/slam_trajectory.txt",
    algorithm="open-vins",
    modality="stereo-inertial",
    camera="t265",
)
```

### Evaluate multiple trials (e.g., 5 runs per sequence)

```python
from rover_eval import evaluate_trials

summary = evaluate_trials(
    gt="/path/to/groundtruth.txt",
    est_paths=[f"/path/to/trial_{i}/slam_trajectory.txt" for i in range(1, 6)],
    algorithm="orb-slam3",
    modality="rgbd",
    camera="d435i",
    compute_rpe=True,
)

print(summary["ape_rmse_mean"], summary["successful_trials"], "/", summary["total_trials"])
```

## CLI Usage

```bash
# Single run
rover-eval \
  --gt /path/to/groundtruth.txt \
  --est /path/to/d435i_mono_slam_trajectory.txt \
  --algorithm dpv_slam \
  --modality mono \
  --camera d435i \
  --rpe

# Multi-trial aggregation
rover-eval \
  --gt /path/to/groundtruth.txt \
  --est trial_1.txt trial_2.txt trial_3.txt trial_4.txt trial_5.txt \
  --algorithm vins_fusion \
  --modality stereo-inertial \
  --camera t265 \
  --output-json results.json
```

## Citation

If you use this library with the ROVER dataset or benchmark, please cite:

> F. Schmidt, J. Daubermann, M. Mitschke, C. Blessing, S. Meyer, M. Enzweiler, and A. Valada, *"ROVER: A Multi-Season Dataset for Visual SLAM,"* IEEE Transactions on Robotics (T-RO), 2025.
