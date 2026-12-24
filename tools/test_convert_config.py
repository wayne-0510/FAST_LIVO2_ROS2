#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Unit tests for tools/convert_config.py covering 4 upstream configs and strict ROS 2 types."""

import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parent.parent
CFG_DIR = REPO_ROOT / "tools" / "testdata" / "upstream_configs"
SCRIPT = REPO_ROOT / "tools" / "convert_config.py"


def _run_convert(config_name: str, camera_name: str, tmpdir: Path, node_name: str = None):
    out_path = tmpdir / f"{config_name}.out.yaml"
    cmd = [
        sys.executable,
        str(SCRIPT),
        "--config",
        str(CFG_DIR / config_name),
        "--camera",
        str(CFG_DIR / camera_name),
        "--out",
        str(out_path),
    ]
    if node_name is not None:
        cmd.extend(["--node-name", node_name])
    res = subprocess.run(cmd, capture_output=True, text=True, check=True)
    assert res.returncode == 0
    return yaml.safe_load(out_path.read_text(encoding="utf-8"))


class TestConvertConfig(unittest.TestCase):
    def _assert_strict_types(self, params: dict):
        # Strictly int (not bool!)
        def is_strict_int(v):
            return type(v) is int

        def is_strict_float(v):
            return type(v) is float

        def is_strict_bool(v):
            return type(v) is bool

        self.assertTrue(is_strict_int(params["common"]["img_en"]))
        self.assertTrue(is_strict_int(params["common"]["lidar_en"]))
        self.assertTrue(is_strict_bool(params["common"]["ros_driver_bug_fix"]))

        for k in ("extrinsic_T", "Pcl"):
            lst = params["extrin_calib"][k]
            self.assertEqual(len(lst), 3)
            self.assertTrue(all(is_strict_float(x) for x in lst), f"{k} must be all floats: {lst}")
        for k in ("extrinsic_R", "Rcl"):
            lst = params["extrin_calib"][k]
            self.assertEqual(len(lst), 9)
            self.assertTrue(all(is_strict_float(x) for x in lst), f"{k} must be all floats: {lst}")

        for k in ("imu_time_offset", "img_time_offset", "lidar_time_offset", "exposure_time_init"):
            self.assertTrue(is_strict_float(params["time_offset"][k]))

        self.assertTrue(is_strict_int(params["preprocess"]["lidar_type"]))
        self.assertTrue(is_strict_int(params["preprocess"]["scan_line"]))
        self.assertTrue(is_strict_float(params["preprocess"]["blind"]))
        self.assertTrue(is_strict_int(params["preprocess"]["point_filter_num"]))
        self.assertTrue(is_strict_float(params["preprocess"]["filter_size_surf"]))
        self.assertTrue(is_strict_bool(params["preprocess"]["feature_extract_enabled"]))
        self.assertTrue(is_strict_bool(params["preprocess"]["hilti_en"]))

        # b_acc_cov and b_gyr_cov must be removed
        self.assertNotIn("b_acc_cov", params["imu"])
        self.assertNotIn("b_gyr_cov", params["imu"])
        self.assertTrue(is_strict_bool(params["imu"]["imu_en"]))
        self.assertTrue(is_strict_int(params["imu"]["imu_int_frame"]))
        self.assertTrue(is_strict_float(params["imu"]["acc_cov"]))
        self.assertTrue(is_strict_float(params["imu"]["gyr_cov"]))
        self.assertTrue(is_strict_bool(params["imu"]["gravity_est_en"]))
        self.assertTrue(is_strict_bool(params["imu"]["ba_bg_est_en"]))

        self.assertTrue(is_strict_bool(params["uav"]["imu_rate_odom"]))
        self.assertTrue(is_strict_bool(params["uav"]["gravity_align_en"]))

        self.assertTrue(is_strict_int(params["lio"]["max_iterations"]))
        for k in ("dept_err", "beam_err", "min_eigen_value", "voxel_size", "sigma_num"):
            self.assertTrue(is_strict_float(params["lio"][k]), f"lio.{k}")
        self.assertTrue(is_strict_int(params["lio"]["max_layer"]))
        self.assertTrue(is_strict_int(params["lio"]["max_points_num"]))
        self.assertTrue(all(is_strict_int(x) for x in params["lio"]["layer_init_num"]))

        self.assertTrue(is_strict_bool(params["local_map"]["map_sliding_en"]))
        self.assertTrue(is_strict_int(params["local_map"]["half_map_size"]))
        self.assertTrue(is_strict_float(params["local_map"]["sliding_thresh"]))

        for k in ("img_point_cov", "inv_expo_cov", "outlier_threshold"):
            self.assertTrue(is_strict_float(params["vio"][k]), f"vio.{k}")
        for k in ("max_iterations", "patch_size", "patch_pyrimid_level", "grid_size", "grid_n_height"):
            self.assertTrue(is_strict_int(params["vio"][k]), f"vio.{k}")
        for k in ("normal_en", "raycast_en", "inverse_composition_en", "exposure_estimate_en",
                  "reject_points_behind_camera"):
            self.assertTrue(is_strict_bool(params["vio"][k]), f"vio.{k}")

        self.assertTrue(is_strict_bool(params["publish"]["dense_map_en"]))
        self.assertTrue(is_strict_int(params["publish"]["pub_scan_num"]))
        self.assertTrue(is_strict_float(params["publish"]["blind_rgb_points"]))
        self.assertTrue(is_strict_bool(params["publish"]["pub_effect_point_en"]))
        self.assertTrue(is_strict_bool(params["publish"]["pub_plane_en"]))
        self.assertTrue(is_strict_int(params["publish"]["path_max_poses"]))
        self.assertEqual(params["publish"]["path_max_poses"], 0)
        self.assertTrue(is_strict_int(params["publish"]["path_stride"]))
        self.assertEqual(params["publish"]["path_stride"], 1)

        self.assertTrue(is_strict_bool(params["pcd_save"]["pcd_save_en"]))
        self.assertTrue(is_strict_int(params["pcd_save"]["type"]))
        self.assertTrue(is_strict_int(params["pcd_save"]["interval"]))
        self.assertTrue(is_strict_float(params["pcd_save"]["filter_size_pcd"]))
        self.assertTrue(is_strict_bool(params["pcd_save"]["colmap_output_en"]))

        self.assertTrue(is_strict_bool(params["image_save"]["img_save_en"]))
        self.assertTrue(is_strict_int(params["image_save"]["interval"]))

        self.assertTrue(is_strict_float(params["debug"]["plot_time"]))
        self.assertTrue(is_strict_int(params["debug"]["frame_cnt"]))
        self.assertTrue(is_strict_bool(params["debug"]["write_debug_files"]))
        self.assertFalse(params["debug"]["write_debug_files"])

        cam = params["camera"]
        self.assertTrue(is_strict_int(cam["width"]))
        self.assertTrue(is_strict_int(cam["height"]))
        for k in ("scale", "fx", "fy", "cx", "cy"):
            self.assertTrue(is_strict_float(cam[k]), f"camera.{k}")
        self.assertEqual(len(cam["distortion"]), 4)
        self.assertTrue(all(is_strict_float(x) for x in cam["distortion"]))

        self.assertTrue(is_strict_int(params["num_threads"]))
        self.assertEqual(params["num_threads"], 1)
        self.assertEqual(params["frames"]["frame_prefix"], "")
        self.assertIs(type(params["frames"]["frame_prefix"]), str)
        self.assertEqual(params["qos"]["input_qos"], "reliable")
        self.assertTrue(is_strict_int(params["qos"]["input_queue_depth"]))
        self.assertTrue(is_strict_int(params["qos"]["queue_warn_size"]))
        self.assertEqual(params["image_transport"], "raw")

    def test_four_upstream_configs(self):
        cases = [
            ("avia.yaml", "camera_pinhole.yaml", "Pinhole", [-0.076160, 0.123001, -0.00113, 0.000251]),
            (
                "NTU_VIRAL.yaml",
                "camera_NTU_VIRAL.yaml",
                "Pinhole",
                [-0.288105327549552, 0.074578284234601, 7.784489598138802e-04, -2.277853975035461e-04],
            ),
            (
                "HILTI22.yaml",
                "camera_fisheye_HILTI22.yaml",
                "EquidistantCamera",
                [-0.03696737352869157, -0.008917880497032812, 0.008912969593422046, -0.0037685977496087313],
            ),
            (
                "MARS_LVIG.yaml",
                "camera_MARS_LVIG.yaml",
                "Pinhole",
                [-0.05729528706141188, 0.1210407244166642, 0.001274128378760289, 0.0004389741530109464],
            ),
        ]
        with tempfile.TemporaryDirectory() as tmp:
            tmpdir = Path(tmp)
            for cfg_name, cam_name, exp_model, exp_dist in cases:
                with self.subTest(config=cfg_name):
                    doc = _run_convert(cfg_name, cam_name, tmpdir)
                    self.assertIn("/**/fast_livo", doc)
                    params = doc["/**/fast_livo"]["ros__parameters"]
                    self._assert_strict_types(params)
                    self.assertEqual(params["camera"]["model"], exp_model)
                    for got, exp in zip(params["camera"]["distortion"], exp_dist):
                        self.assertAlmostEqual(got, exp, places=15)

    def test_rcl_precision_preserved_verbatim(self):
        with tempfile.TemporaryDirectory() as tmp:
            doc = _run_convert("avia.yaml", "camera_pinhole.yaml", Path(tmp))
            rcl = doc["/**/fast_livo"]["ros__parameters"]["extrin_calib"]["Rcl"]
            expected = [
                0.00610193, -0.999863, -0.0154172,
                -0.00615449, 0.0153796, -0.999863,
                0.999962, 0.00619598, -0.0060598,
            ]
            self.assertEqual(rcl, expected)


if __name__ == "__main__":
    unittest.main()
