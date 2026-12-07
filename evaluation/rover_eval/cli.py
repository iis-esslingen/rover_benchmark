"""Minimal command-line interface for ``rover-eval``."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from rover_eval.algorithms import ALL_MODALITIES, SLAM_ALGORITHMS
from rover_eval.calibration import CAMERA_CALIBRATIONS, DEFAULT_YAW_OFFSET_DEG
from rover_eval.evaluator import evaluate_trajectory, evaluate_trials


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="rover-eval",
        description="Evaluate SLAM trajectories on the ROVER benchmark using evo.",
    )
    parser.add_argument(
        "--gt",
        required=True,
        help="Path to the ground-truth trajectory file (TUM, position-only, or EuRoC CSV).",
    )
    parser.add_argument(
        "--est",
        required=True,
        nargs="+",
        help="Path(s) to estimated SLAM trajectory file(s). Pass multiple files to aggregate trials.",
    )
    parser.add_argument(
        "--camera",
        choices=sorted(CAMERA_CALIBRATIONS.keys()),
        default=None,
        help="Camera sensor used to transform the camera trajectory to the UGV rotation axis.",
    )
    parser.add_argument(
        "--algorithm",
        choices=sorted(SLAM_ALGORITHMS.keys()),
        default=None,
        help="SLAM algorithm identifier.",
    )
    parser.add_argument(
        "--modality",
        choices=sorted(ALL_MODALITIES),
        default=None,
        help="Sensor modality (selects Sim(3) for 'mono' and SE(3) for metric modalities).",
    )
    parser.add_argument(
        "--correct-scale",
        action="store_true",
        default=None,
        help="Force Sim(3) alignment with scale correction.",
    )
    parser.add_argument(
        "--no-scale",
        dest="correct_scale",
        action="store_false",
        help="Force SE(3) alignment without scale correction.",
    )
    parser.add_argument(
        "--no-calibration",
        action="store_true",
        help="Skip camera-to-rotation-axis calibration transformation (use if trajectory is already transformed).",
    )
    parser.add_argument(
        "--yaw-offset-deg",
        type=float,
        default=DEFAULT_YAW_OFFSET_DEG,
        help=f"Calibration yaw offset around z in degrees (default: {DEFAULT_YAW_OFFSET_DEG}).",
    )
    parser.add_argument(
        "--t-max-diff",
        type=float,
        default=0.01,
        help="Maximum timestamp difference in seconds for association (default: 0.01).",
    )
    parser.add_argument(
        "--interpolate-gt",
        action="store_true",
        help="Linearly interpolate ground-truth positions at the estimated timestamps.",
    )
    parser.add_argument(
        "--rpe",
        action="store_true",
        help="Also compute Relative Pose Error (RPE).",
    )
    parser.add_argument(
        "--rpe-delta",
        type=float,
        default=1.0,
        help="RPE delta value (default: 1.0).",
    )
    parser.add_argument(
        "--rpe-delta-unit",
        choices=["m", "f", "s"],
        default="m",
        help="RPE delta unit: meters ('m'), frames ('f'), or seconds ('s') (default: 'm').",
    )
    parser.add_argument(
        "--save-ape-zip",
        default=None,
        help="Save evo APE result archive (.zip) (single trajectory only).",
    )
    parser.add_argument(
        "--save-rpe-zip",
        default=None,
        help="Save evo RPE result archive (.zip) (single trajectory only).",
    )
    parser.add_argument(
        "--plot",
        default=None,
        help="Save 2D XY APE trajectory plot image (single trajectory only).",
    )
    parser.add_argument(
        "--output-json",
        default=None,
        help="Optional path to write the evaluation summary as JSON.",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    common_kwargs = dict(
        camera=args.camera,
        algorithm=args.algorithm,
        modality=args.modality,
        correct_scale=args.correct_scale,
        apply_calibration=not args.no_calibration,
        yaw_offset_deg=args.yaw_offset_deg,
        t_max_diff=args.t_max_diff,
        interpolate_gt=args.interpolate_gt,
        compute_rpe=args.rpe,
        rpe_delta=args.rpe_delta,
        rpe_delta_unit=args.rpe_delta_unit,
    )

    if len(args.est) == 1:
        res = evaluate_trajectory(
            gt=args.gt,
            est=args.est[0],
            save_ape_zip=args.save_ape_zip,
            save_rpe_zip=args.save_rpe_zip,
            plot_path=args.plot,
            **common_kwargs,
        )
        payload = res.to_dict()
    else:
        payload = evaluate_trials(
            gt=args.gt,
            est_paths=args.est,
            **common_kwargs,
        )

    output_text = json.dumps(payload, indent=2)
    if args.output_json:
        out_path = Path(args.output_json)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(output_text + "\n", encoding="utf-8")
    else:
        print(output_text)

    return 0


if __name__ == "__main__":
    sys.exit(main())
