"""SLAM algorithm presets and alignment policies for the ROVER benchmark.

Covers the six SLAM algorithms evaluated in the ROVER Visual SLAM Benchmark:
- ORB-SLAM3
- Open-VINS
- DROID-SLAM
- DPV-SLAM
- VINS-Fusion
- SVO-Pro
"""

from __future__ import annotations

from dataclasses import dataclass

# Modalities where metric scale is unobservable (require Sim(3) alignment)
MONOCULAR_MODALITIES: frozenset[str] = frozenset({"mono"})

# Modalities where metric scale is observable (use SE(3) alignment)
METRIC_MODALITIES: frozenset[str] = frozenset(
    {
        "mono-inertial",
        "stereo",
        "stereo-inertial",
        "rgbd",
        "rgbd-inertial",
    }
)

ALL_MODALITIES: frozenset[str] = MONOCULAR_MODALITIES | METRIC_MODALITIES

_MODALITY_ALIASES: dict[str, str] = {
    "mono": "mono",
    "monocular": "mono",
    "mono-inertial": "mono-inertial",
    "mono_inertial": "mono-inertial",
    "monocular-inertial": "mono-inertial",
    "vio": "mono-inertial",
    "stereo": "stereo",
    "stereo-inertial": "stereo-inertial",
    "stereo_inertial": "stereo-inertial",
    "rgbd": "rgbd",
    "rgb-d": "rgbd",
    "rgb_d": "rgbd",
    "rgbd-inertial": "rgbd-inertial",
    "rgbd_inertial": "rgbd-inertial",
    "rgb-d-inertial": "rgbd-inertial",
}


@dataclass(frozen=True)
class SlamAlgorithmSpec:
    """Configuration metadata for a SLAM algorithm in the ROVER benchmark."""

    name: str
    display_name: str
    aliases: tuple[str, ...]
    modalities: tuple[str, ...]
    cameras_by_modality: dict[str, tuple[str, ...]]
    apply_calibration: bool = True

    def requires_scale_alignment(self, modality: str) -> bool:
        """Return True if Sim(3) scale alignment is needed for this modality."""
        norm_mod = normalize_modality(modality)
        return norm_mod in MONOCULAR_MODALITIES


SLAM_ALGORITHMS: dict[str, SlamAlgorithmSpec] = {
    "orb_slam3": SlamAlgorithmSpec(
        name="orb_slam3",
        display_name="ORB-SLAM3",
        aliases=("orb-slam3", "orb_slam3", "orbslam3", "orb_slam3_ros"),
        modalities=(
            "mono",
            "mono-inertial",
            "stereo",
            "stereo-inertial",
            "rgbd",
            "rgbd-inertial",
        ),
        cameras_by_modality={
            "mono": ("d435i", "t265", "pi_cam_02"),
            "mono-inertial": ("d435i", "t265", "pi_cam_02"),
            "stereo": ("t265",),
            "stereo-inertial": ("t265",),
            "rgbd": ("d435i",),
            "rgbd-inertial": ("d435i",),
        },
    ),
    "open_vins": SlamAlgorithmSpec(
        name="open_vins",
        display_name="Open-VINS",
        aliases=("open-vins", "open_vins", "openvins", "ov_msckf"),
        modalities=("mono-inertial", "stereo-inertial"),
        cameras_by_modality={
            "mono-inertial": ("d435i", "t265", "pi_cam_02"),
            "stereo-inertial": ("t265",),
        },
    ),
    "droid_slam": SlamAlgorithmSpec(
        name="droid_slam",
        display_name="DROID-SLAM",
        aliases=("droid-slam", "droid_slam", "droidslam"),
        modalities=("mono", "stereo", "rgbd"),
        cameras_by_modality={
            "mono": ("d435i", "t265", "pi_cam_02"),
            "stereo": ("t265",),
            "rgbd": ("d435i",),
        },
    ),
    "dpv_slam": SlamAlgorithmSpec(
        name="dpv_slam",
        display_name="DPV-SLAM",
        aliases=("dpv-slam", "dpv_slam", "dpvslam"),
        modalities=("mono",),
        cameras_by_modality={
            "mono": ("d435i", "t265", "pi_cam_02"),
        },
    ),
    "vins_fusion": SlamAlgorithmSpec(
        name="vins_fusion",
        display_name="VINS-Fusion",
        aliases=("vins-fusion", "vins_fusion", "vinsfusion", "vins"),
        modalities=("mono-inertial", "stereo", "stereo-inertial"),
        cameras_by_modality={
            "mono-inertial": ("d435i", "t265", "pi_cam_02"),
            "stereo": ("t265",),
            "stereo-inertial": ("t265",),
        },
    ),
    "svo_pro": SlamAlgorithmSpec(
        name="svo_pro",
        display_name="SVO-Pro",
        aliases=("svo-pro", "svo_pro", "svopro", "svo_ros", "svo"),
        modalities=("mono", "mono-inertial", "stereo", "stereo-inertial"),
        cameras_by_modality={
            "mono": ("d435i", "t265", "pi_cam_02"),
            "mono-inertial": ("d435i", "t265", "pi_cam_02"),
            "stereo": ("t265",),
            "stereo-inertial": ("t265",),
        },
    ),
}

_ALGORITHM_ALIAS_MAP: dict[str, str] = {
    alias: spec.name
    for spec in SLAM_ALGORITHMS.values()
    for alias in spec.aliases
}


def normalize_modality(modality: str) -> str:
    """Normalize a sensor modality name (e.g. 'RGB-D' -> 'rgbd')."""
    key = modality.strip().lower()
    if key not in _MODALITY_ALIASES:
        supported = ", ".join(sorted(ALL_MODALITIES))
        raise ValueError(f"Unknown modality '{modality}'. Supported modalities: {supported}")
    return _MODALITY_ALIASES[key]


def get_algorithm(name: str) -> SlamAlgorithmSpec:
    """Look up a ROVER SLAM algorithm specification by name or alias."""
    key = name.strip().lower()
    if key not in _ALGORITHM_ALIAS_MAP:
        supported = ", ".join(spec.display_name for spec in SLAM_ALGORITHMS.values())
        raise ValueError(f"Unknown SLAM algorithm '{name}'. Supported algorithms: {supported}")
    return SLAM_ALGORITHMS[_ALGORITHM_ALIAS_MAP[key]]


def requires_scale_alignment(modality: str) -> bool:
    """Return True for monocular visual-only modalities (Sim(3)), False for metric (SE(3))."""
    return normalize_modality(modality) in MONOCULAR_MODALITIES
