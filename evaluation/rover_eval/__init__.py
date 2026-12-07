"""Lightweight trajectory evaluation utilities for the ROVER Visual SLAM Benchmark."""

from rover_eval.algorithms import (
    ALL_MODALITIES,
    METRIC_MODALITIES,
    MONOCULAR_MODALITIES,
    SLAM_ALGORITHMS,
    SlamAlgorithmSpec,
    get_algorithm,
    normalize_modality,
    requires_scale_alignment,
)
from rover_eval.calibration import (
    CALIB_D435I,
    CALIB_PI_CAM_02,
    CALIB_T265,
    CAMERA_CALIBRATIONS,
    DEFAULT_YAW_OFFSET_DEG,
    get_calibration_matrix,
    normalize_camera_name,
    transform_poses,
    transform_trajectory,
)
from rover_eval.evaluator import (
    EvaluationResult,
    evaluate_trajectory,
    evaluate_trials,
)
from rover_eval.io import (
    interpolate_ground_truth_positions,
    load_trajectory,
    save_tum_trajectory,
)

__all__ = [
    "ALL_MODALITIES",
    "CALIB_D435I",
    "CALIB_PI_CAM_02",
    "CALIB_T265",
    "CAMERA_CALIBRATIONS",
    "DEFAULT_YAW_OFFSET_DEG",
    "EvaluationResult",
    "METRIC_MODALITIES",
    "MONOCULAR_MODALITIES",
    "SLAM_ALGORITHMS",
    "SlamAlgorithmSpec",
    "evaluate_trajectory",
    "evaluate_trials",
    "get_algorithm",
    "get_calibration_matrix",
    "interpolate_ground_truth_positions",
    "load_trajectory",
    "normalize_camera_name",
    "normalize_modality",
    "requires_scale_alignment",
    "save_tum_trajectory",
    "transform_poses",
    "transform_trajectory",
]
