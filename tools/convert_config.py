#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Convert upstream FAST-LIVO2 ROS 1 YAML (+ camera YAML) to a strictly typed ROS 2 params YAML."""

import argparse
import os
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional

import yaml


def _as_bool(val: Any, default: bool) -> bool:
    if val is None:
        return bool(default)
    if isinstance(val, bool):
        return val
    if isinstance(val, (int, float)):
        return bool(val != 0)
    if isinstance(val, str):
        lower = val.strip().lower()
        if lower in ("true", "1", "yes", "on"):
            return True
        if lower in ("false", "0", "no", "off"):
            return False
    raise ValueError(f"Cannot convert {val!r} to bool")


def _as_int(val: Any, default: int) -> int:
    if val is None:
        return int(default)
    if isinstance(val, bool):
        return int(val)
    if isinstance(val, int):
        return val
    if isinstance(val, float):
        return int(round(val))
    return int(val)


def _as_float(val: Any, default: float) -> float:
    if val is None:
        return float(default)
    if isinstance(val, bool):
        raise ValueError(f"Cannot convert bool {val!r} to float")
    return float(val)


def _as_float_list(val: Any, default: List[float], expected_len: int, key: str) -> List[float]:
    if val is None:
        return [float(x) for x in default]
    if not isinstance(val, list) or len(val) != expected_len:
        raise ValueError(f"Parameter '{key}' must be a list of length {expected_len}, got {val!r}")
    return [_as_float(x, 0.0) for x in val]


def _as_int_list(val: Any, default: List[int]) -> List[int]:
    if val is None:
        return [int(x) for x in default]
    if not isinstance(val, list):
        raise ValueError(f"Expected int list, got {val!r}")
    return [_as_int(x, 0) for x in val]


def _get_sec(root: Dict[str, Any], name: str) -> Dict[str, Any]:
    sec = root.get(name)
    return sec if isinstance(sec, dict) else {}


def _req(root: Dict[str, Any], key: str, path: str) -> Any:
    if key not in root or root[key] is None:
        raise ValueError(f"Missing required camera parameter '{key}' in {path}")
    return root[key]


def convert_camera(camera_data: Dict[str, Any], camera_path: str) -> Dict[str, Any]:
    model = str(_req(camera_data, "cam_model", camera_path))
    if model == "Pinhole":
        dist = [
            _as_float(camera_data.get("cam_d0"), 0.0),
            _as_float(camera_data.get("cam_d1"), 0.0),
            _as_float(camera_data.get("cam_d2"), 0.0),
            _as_float(camera_data.get("cam_d3"), 0.0),
        ]
    elif model == "EquidistantCamera":
        dist = [
            _as_float(camera_data.get("k1"), 0.0),
            _as_float(camera_data.get("k2"), 0.0),
            _as_float(camera_data.get("k3"), 0.0),
            _as_float(camera_data.get("k4"), 0.0),
        ]
    else:
        raise ValueError(f"Unsupported cam_model '{model}' in {camera_path}")

    return {
        "model": model,
        "width": _as_int(_req(camera_data, "cam_width", camera_path), 0),
        "height": _as_int(_req(camera_data, "cam_height", camera_path), 0),
        "scale": _as_float(camera_data.get("scale"), 1.0),
        "fx": _as_float(_req(camera_data, "cam_fx", camera_path), 0.0),
        "fy": _as_float(_req(camera_data, "cam_fy", camera_path), 0.0),
        "cx": _as_float(_req(camera_data, "cam_cx", camera_path), 0.0),
        "cy": _as_float(_req(camera_data, "cam_cy", camera_path), 0.0),
        "distortion": dist,
    }


def convert_config(
    src: Dict[str, Any],
    camera_data: Optional[Dict[str, Any]] = None,
    camera_path: str = "",
    num_threads: int = 1,
) -> Dict[str, Any]:
    common = _get_sec(src, "common")
    extrin = _get_sec(src, "extrin_calib")
    time_off = _get_sec(src, "time_offset")
    pre = _get_sec(src, "preprocess")
    imu = _get_sec(src, "imu")
    uav = _get_sec(src, "uav")
    lio = _get_sec(src, "lio")
    local_map = _get_sec(src, "local_map")
    vio = _get_sec(src, "vio")
    publish = _get_sec(src, "publish")
    pcd_save = _get_sec(src, "pcd_save")
    img_save = _get_sec(src, "image_save")
    debug = _get_sec(src, "debug")

    identity9 = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]

    params: Dict[str, Any] = {
        "common": {
            "img_en": _as_int(common.get("img_en"), 1),
            "lidar_en": _as_int(common.get("lidar_en"), 1),
            "ros_driver_bug_fix": _as_bool(common.get("ros_driver_bug_fix"), False),
        },
        "extrin_calib": {
            "extrinsic_T": _as_float_list(
                extrin.get("extrinsic_T"), [0.0, 0.0, 0.0], 3, "extrin_calib.extrinsic_T"
            ),
            "extrinsic_R": _as_float_list(
                extrin.get("extrinsic_R"), identity9, 9, "extrin_calib.extrinsic_R"
            ),
            "Pcl": _as_float_list(
                extrin.get("Pcl"), [0.0, 0.0, 0.0], 3, "extrin_calib.Pcl"
            ),
            # Preserve upstream Rcl precision verbatim; do not re-orthogonalize.
            "Rcl": _as_float_list(
                extrin.get("Rcl"), identity9, 9, "extrin_calib.Rcl"
            ),
        },
        "time_offset": {
            "imu_time_offset": _as_float(time_off.get("imu_time_offset"), 0.0),
            "img_time_offset": _as_float(time_off.get("img_time_offset"), 0.0),
            "lidar_time_offset": _as_float(time_off.get("lidar_time_offset"), 0.0),
            "exposure_time_init": _as_float(time_off.get("exposure_time_init"), 0.0),
        },
        "preprocess": {
            "lidar_type": _as_int(pre.get("lidar_type"), 1),
            "scan_line": _as_int(pre.get("scan_line"), 6),
            "blind": _as_float(pre.get("blind"), 0.01),
            "point_filter_num": _as_int(pre.get("point_filter_num"), 3),
            "filter_size_surf": _as_float(pre.get("filter_size_surf"), 0.5),
            "feature_extract_enabled": _as_bool(pre.get("feature_extract_enabled"), False),
            "hilti_en": _as_bool(pre.get("hilti_en"), False),
        },
        # Intentionally omit upstream-unused b_acc_cov and b_gyr_cov.
        "imu": {
            "imu_en": _as_bool(imu.get("imu_en"), False),
            "imu_int_frame": _as_int(imu.get("imu_int_frame"), 3),
            "acc_cov": _as_float(imu.get("acc_cov"), 1.0),
            "gyr_cov": _as_float(imu.get("gyr_cov"), 1.0),
            "gravity_est_en": _as_bool(imu.get("gravity_est_en"), True),
            "ba_bg_est_en": _as_bool(imu.get("ba_bg_est_en"), True),
        },
        "uav": {
            "imu_rate_odom": _as_bool(uav.get("imu_rate_odom"), False),
            "gravity_align_en": _as_bool(uav.get("gravity_align_en"), False),
        },
        "lio": {
            "max_iterations": _as_int(lio.get("max_iterations"), 5),
            "dept_err": _as_float(lio.get("dept_err"), 0.05),
            "beam_err": _as_float(lio.get("beam_err"), 0.02),
            "min_eigen_value": _as_float(lio.get("min_eigen_value"), 0.01),
            "voxel_size": _as_float(lio.get("voxel_size"), 0.5),
            "max_layer": _as_int(lio.get("max_layer"), 1),
            "max_points_num": _as_int(lio.get("max_points_num"), 50),
            "layer_init_num": _as_int_list(lio.get("layer_init_num"), [5, 5, 5, 5, 5]),
            "sigma_num": _as_float(lio.get("sigma_num"), 3.0),
        },
        "local_map": {
            "map_sliding_en": _as_bool(local_map.get("map_sliding_en"), False),
            "half_map_size": _as_int(local_map.get("half_map_size"), 100),
            "sliding_thresh": _as_float(local_map.get("sliding_thresh"), 8.0),
        },
        "vio": {
            "max_iterations": _as_int(vio.get("max_iterations"), 5),
            "img_point_cov": _as_float(vio.get("img_point_cov"), 100.0),
            "patch_size": _as_int(vio.get("patch_size"), 8),
            "patch_pyrimid_level": _as_int(vio.get("patch_pyrimid_level"), 3),
            "normal_en": _as_bool(vio.get("normal_en"), True),
            "raycast_en": _as_bool(vio.get("raycast_en"), False),
            "inverse_composition_en": _as_bool(vio.get("inverse_composition_en"), False),
            "exposure_estimate_en": _as_bool(vio.get("exposure_estimate_en"), True),
            "reject_points_behind_camera": _as_bool(vio.get("reject_points_behind_camera"), False),
            "inv_expo_cov": _as_float(vio.get("inv_expo_cov"), 0.2),
            "outlier_threshold": _as_float(vio.get("outlier_threshold"), 1000.0),
            "grid_size": _as_int(vio.get("grid_size"), 5),
            "grid_n_height": _as_int(vio.get("grid_n_height"), 17),
        },
        "publish": {
            "dense_map_en": _as_bool(publish.get("dense_map_en"), False),
            "pub_scan_num": _as_int(publish.get("pub_scan_num"), 1),
            "blind_rgb_points": _as_float(publish.get("blind_rgb_points"), 0.01),
            "pub_effect_point_en": _as_bool(publish.get("pub_effect_point_en"), False),
            "pub_plane_en": _as_bool(publish.get("pub_plane_en"), False),
            "path_max_poses": _as_int(publish.get("path_max_poses"), 0),
            "path_stride": _as_int(publish.get("path_stride"), 1),
        },
        "pcd_save": {
            "pcd_save_en": _as_bool(pcd_save.get("pcd_save_en"), False),
            "type": _as_int(pcd_save.get("type"), 0),
            "interval": _as_int(pcd_save.get("interval"), -1),
            "filter_size_pcd": _as_float(pcd_save.get("filter_size_pcd"), 0.5),
            "colmap_output_en": _as_bool(pcd_save.get("colmap_output_en"), False),
        },
        "image_save": {
            "img_save_en": _as_bool(img_save.get("img_save_en"), False),
            "interval": _as_int(img_save.get("interval"), 1),
        },
        "debug": {
            "plot_time": _as_float(debug.get("plot_time"), -10.0),
            "frame_cnt": _as_int(debug.get("frame_cnt"), 6),
            "write_debug_files": _as_bool(debug.get("write_debug_files"), False),
        },
        "num_threads": _as_int(num_threads, 1),
        "output_dir": "",
        "frames": {
            "frame_prefix": "",
            "odom": "odom",
            "base": "base_link",
            "lidar": "lidar_link",
            "camera": "camera_optical_frame",
        },
        "qos": {
            "input_qos": "reliable",
            "input_queue_depth": 1000,
            "queue_warn_size": 2000,
        },
        "image_transport": "raw",
        "offline": {
            "lidar_topic": str(common.get("lid_topic", "/livox/lidar")),
            "imu_topic": str(common.get("imu_topic", "/livox/imu")),
            "image_topic": str(common.get("img_topic", "/left_camera/image")),
        },
        "eval": {
            "trajectory_output_path": "",
            "exact_trajectory_output_path": "",
            "timings_output_path": "",
        },
    }

    if camera_data is not None:
        params["camera"] = convert_camera(camera_data, camera_path)
    elif params["common"]["img_en"] and params["common"]["lidar_en"]:
        raise ValueError("--camera is required when img_en and lidar_en are both enabled")
    else:
        params["camera"] = {
            "model": "Pinhole",
            "width": 0,
            "height": 0,
            "scale": 1.0,
            "fx": 0.0,
            "fy": 0.0,
            "cx": 0.0,
            "cy": 0.0,
            "distortion": [0.0, 0.0, 0.0, 0.0],
        }

    return params


def _yaml_dump(data: Dict[str, Any]) -> str:
    class _Dumper(yaml.SafeDumper):
        pass

    # Ensure Python floats always render with a decimal point or exponent
    # so rclcpp parses them as DOUBLE instead of INTEGER.
    def _represent_float(dumper: yaml.SafeDumper, value: float):
        text = repr(value)
        if "." not in text and "e" not in text and "E" not in text and "inf" not in text and "nan" not in text:
            text += ".0"
        return dumper.represent_scalar("tag:yaml.org,2002:float", text)

    _Dumper.add_representer(float, _represent_float)
    return yaml.dump(data, Dumper=_Dumper, sort_keys=False, default_flow_style=False)


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Convert upstream ROS 1 FAST-LIVO2 YAML to ROS 2 params YAML.")
    parser.add_argument("--config", required=True, help="Path to upstream ROS 1 config YAML")
    parser.add_argument("--camera", default=None, help="Path to upstream camera YAML")
    parser.add_argument("--out", required=True, help="Output ROS 2 params YAML path")
    parser.add_argument("--node-name", default="/**/fast_livo", help="Top-level ROS 2 node name key")
    parser.add_argument("--num-threads", type=int, default=1, help="Default num_threads value")
    args = parser.parse_args(argv)

    with open(args.config, "r", encoding="utf-8") as f:
        src = yaml.safe_load(f) or {}

    camera_data = None
    if args.camera:
        with open(args.camera, "r", encoding="utf-8") as f:
            camera_data = yaml.safe_load(f) or {}

    params = convert_config(src, camera_data, args.camera or "", num_threads=args.num_threads)
    out_doc = {args.node_name: {"ros__parameters": params}}

    cmd_parts = ["python3 tools/convert_config.py", f"--config {args.config}"]
    if args.camera:
        cmd_parts.append(f"--camera {args.camera}")
    cmd_parts.append(f"--out {args.out}")
    if args.node_name != "/**/fast_livo":
        cmd_parts.append(f"--node-name {args.node_name}")
    if args.num_threads != 1:
        cmd_parts.append(f"--num-threads {args.num_threads}")
    header = "# Generated by: " + " ".join(cmd_parts) + "\n"

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(header + _yaml_dump(out_doc), encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
