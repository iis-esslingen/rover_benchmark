"""Unit tests for rover_eval."""

from __future__ import annotations

import importlib.util
import tempfile
import unittest
from pathlib import Path

HAS_NUMPY = importlib.util.find_spec("numpy") is not None
HAS_SCIPY = importlib.util.find_spec("scipy") is not None
HAS_EVO = importlib.util.find_spec("evo") is not None

def _load_algorithms_module():
    if HAS_NUMPY and HAS_SCIPY:
        import rover_eval.algorithms as mod
        return mod
    import sys

    spec = importlib.util.spec_from_file_location(
        "rover_eval_algorithms",
        Path(__file__).resolve().parents[1] / "rover_eval" / "algorithms.py",
    )
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    assert spec.loader is not None
    spec.loader.exec_module(mod)
    return mod


_alg = _load_algorithms_module()
SLAM_ALGORITHMS = _alg.SLAM_ALGORITHMS
get_algorithm = _alg.get_algorithm
normalize_modality = _alg.normalize_modality
requires_scale_alignment = _alg.requires_scale_alignment


class TestAlgorithms(unittest.TestCase):
    def test_all_six_algorithms_registered(self):
        expected = {
            "orb_slam3",
            "open_vins",
            "droid_slam",
            "dpv_slam",
            "vins_fusion",
            "svo_pro",
        }
        self.assertEqual(set(SLAM_ALGORITHMS.keys()), expected)

    def test_aliases_resolve(self):
        self.assertEqual(get_algorithm("ORB-SLAM3").name, "orb_slam3")
        self.assertEqual(get_algorithm("orb_slam3_ros").name, "orb_slam3")
        self.assertEqual(get_algorithm("Open-VINS").name, "open_vins")
        self.assertEqual(get_algorithm("ov_msckf").name, "open_vins")
        self.assertEqual(get_algorithm("DROID-SLAM").name, "droid_slam")
        self.assertEqual(get_algorithm("DPV-SLAM").name, "dpv_slam")
        self.assertEqual(get_algorithm("VINS-Fusion").name, "vins_fusion")
        self.assertEqual(get_algorithm("vins").name, "vins_fusion")
        self.assertEqual(get_algorithm("SVO-Pro").name, "svo_pro")
        self.assertEqual(get_algorithm("svo_ros").name, "svo_pro")

    def test_unknown_algorithm_raises(self):
        with self.assertRaises(ValueError):
            get_algorithm("unknown-slam")

    def test_scale_alignment_policy(self):
        self.assertTrue(requires_scale_alignment("mono"))
        self.assertTrue(requires_scale_alignment("Monocular"))
        for metric_mod in (
            "mono-inertial",
            "stereo",
            "stereo-inertial",
            "rgbd",
            "RGB-D",
            "rgbd-inertial",
        ):
            self.assertFalse(requires_scale_alignment(metric_mod))
            self.assertIn(normalize_modality(metric_mod), {
                "mono-inertial",
                "stereo",
                "stereo-inertial",
                "rgbd",
                "rgbd-inertial",
            })


@unittest.skipUnless(HAS_NUMPY and HAS_SCIPY, "requires numpy and scipy")
class TestCalibration(unittest.TestCase):
    def test_transform_poses_matches_notebook_reference(self):
        import numpy as np
        from scipy.spatial.transform import Rotation

        from rover_eval.calibration import CALIB_D435I, transform_poses

        positions = np.array([[1.0, 2.0, 3.0], [4.0, -1.0, 0.5]])
        quats = np.array([[0.1, -0.2, 0.3, 0.9], [0.0, 0.0, 0.0, 0.0]])  # 2nd is zero-norm

        adj_pos, adj_quat = transform_poses(positions, quats, CALIB_D435I, yaw_offset_deg=90.0)

        # Reference calculation matching eval.ipynb Cell 30
        q0 = quats[0] / np.linalg.norm(quats[0])
        r_adj = (
            Rotation.from_quat(q0)
            * Rotation.from_matrix(CALIB_D435I[:3, :3])
            * Rotation.from_euler("z", 90.0, degrees=True)
        )
        p0_ref = positions[0] + r_adj.apply(CALIB_D435I[:3, 3])
        q0_ref = r_adj.as_quat()

        np.testing.assert_allclose(adj_pos[0], p0_ref, atol=1e-12)
        np.testing.assert_allclose(adj_quat[0], q0_ref, atol=1e-12)
        # Zero-norm quaternion keeps position and gets identity quaternion
        np.testing.assert_allclose(adj_pos[1], positions[1], atol=1e-12)
        np.testing.assert_allclose(adj_quat[1], [0.0, 0.0, 0.0, 1.0], atol=1e-12)


@unittest.skipUnless(HAS_NUMPY and HAS_SCIPY and HAS_EVO, "requires numpy, scipy, and evo")
class TestEvaluatorEndToEnd(unittest.TestCase):
    def test_evaluate_synthetic_trajectory(self):
        import numpy as np
        from scipy.spatial.transform import Rotation

        from rover_eval import CALIB_D435I, evaluate_trajectory, evaluate_trials, transform_poses

        ts = np.linspace(0.0, 10.0, 101)
        cam_pos = np.column_stack([ts, np.sin(ts), np.zeros_like(ts)])
        cam_quat = np.tile([0.0, 0.0, 0.0, 1.0], (len(ts), 1))

        # Ground truth is the calibrated prism trajectory with a rigid SE(3) offset
        prism_pos, _ = transform_poses(cam_pos, cam_quat, CALIB_D435I, yaw_offset_deg=90.0)
        rot_world = Rotation.from_euler("z", 35.0, degrees=True)
        gt_pos = rot_world.apply(prism_pos) + np.array([10.0, -5.0, 2.0])

        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            gt_file = tmp / "groundtruth.txt"
            est_file = tmp / "est.txt"

            # Position-only GT (4 columns: t x y z)
            np.savetxt(gt_file, np.column_stack([ts, gt_pos]))
            # Estimated trajectory in TUM format (8 columns)
            np.savetxt(est_file, np.column_stack([ts, cam_pos, cam_quat]))

            res = evaluate_trajectory(
                gt=gt_file,
                est=est_file,
                algorithm="orb-slam3",
                modality="rgbd",
                camera="d435i",
                compute_rpe=True,
                save_ape_zip=tmp / "ape.zip",
            )
            self.assertEqual(res.alignment, "se3")
            self.assertEqual(res.num_matched_poses, len(ts))
            self.assertLess(res.ape_rmse, 1e-6)
            self.assertIsNotNone(res.rpe_rmse)
            self.assertLess(res.rpe_rmse, 1e-6)
            self.assertTrue((tmp / "ape.zip").is_file())

            # Monocular scaled trajectory should also align cleanly under Sim(3)
            est_mono = tmp / "est_mono.txt"
            np.savetxt(est_mono, np.column_stack([ts, cam_pos * 0.5, cam_quat]))
            res_mono = evaluate_trajectory(
                gt=gt_file,
                est=est_mono,
                algorithm="dpv-slam",
                modality="mono",
                camera="d435i",
            )
            self.assertEqual(res_mono.alignment, "sim3")

            # Multi-trial aggregation handles missing files gracefully
            summary = evaluate_trials(
                gt=gt_file,
                est_paths=[est_file, tmp / "missing.txt"],
                algorithm="orb-slam3",
                modality="rgbd",
                camera="d435i",
            )
            self.assertEqual(summary["total_trials"], 2)
            self.assertEqual(summary["successful_trials"], 1)
            self.assertLess(summary["ape_rmse_mean"], 1e-6)


if __name__ == "__main__":
    unittest.main()
