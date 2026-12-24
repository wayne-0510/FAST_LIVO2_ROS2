# SPDX-License-Identifier: GPL-2.0-only
"""Standalone companion MCAP bag recorder (isolated OS process, 8 GB RAM safe).

Never co-locate inside the LivoNode component_container: keeps disk I/O and
process-global Eigen state strictly isolated.
"""

import datetime
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def _parse_bool(value: str, name: str) -> bool:
    low = value.strip().lower()
    if low in ("true", "1", "yes", "on"):
        return True
    if low in ("false", "0", "no", "off"):
        return False
    raise ValueError(f"Invalid boolean for '{name}': {value!r}")


def _launch_setup(context, *args, **kwargs):
    output_dir = LaunchConfiguration("output_dir").perform(context).strip()
    prefix = LaunchConfiguration("prefix").perform(context).strip() or "companion"
    namespace = LaunchConfiguration("namespace").perform(context).strip().rstrip("/")
    lidar_topic = LaunchConfiguration("lidar_topic").perform(context).strip()
    imu_topic = LaunchConfiguration("imu_topic").perform(context).strip()
    image_topic = LaunchConfiguration("image_topic").perform(context).strip()
    image_transport = LaunchConfiguration("image_transport").perform(context).strip()
    record_imu_rate_odom = _parse_bool(
        LaunchConfiguration("record_imu_rate_odom").perform(context),
        "record_imu_rate_odom",
    )
    compression = LaunchConfiguration("compression").perform(context).strip()
    sensor_qos = LaunchConfiguration("sensor_qos").perform(context).strip().lower()
    qos_depth_raw = LaunchConfiguration("qos_depth").perform(context).strip()
    qos_overrides_path = LaunchConfiguration("qos_profile_overrides_path").perform(context).strip()
    max_bag_size = LaunchConfiguration("max_bag_size_bytes").perform(context).strip()
    max_cache_size = LaunchConfiguration("max_cache_size_bytes").perform(context).strip()

    if image_transport == "compressed":
        img_rec_topic = (
            image_topic if image_topic.endswith("/compressed") else f"{image_topic}/compressed"
        )
    elif image_transport == "raw":
        img_rec_topic = image_topic
    else:
        raise ValueError(
            f"Invalid image_transport {image_transport!r} (expected 'raw' or 'compressed')"
        )

    ns_prefix = f"/{namespace.lstrip('/')}" if namespace else ""
    topics = [
        lidar_topic,
        imu_topic,
        img_rec_topic,
        f"{ns_prefix}/fast_livo/odometry",
    ]
    if record_imu_rate_odom:
        topics.append(f"{ns_prefix}/fast_livo/odometry/imu_rate")
    topics.extend(["/tf", "/tf_static"])

    os.makedirs(output_dir, exist_ok=True)
    ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    bag_uri = os.path.join(output_dir, f"{prefix}_{ts}")

    if not qos_overrides_path:
        if sensor_qos == "reliable":
            rec_rel = "reliable"
        elif sensor_qos in ("sensor_data", "best_effort"):
            rec_rel = "best_effort"
        else:
            raise ValueError(
                f"Invalid sensor_qos {sensor_qos!r} (expected 'reliable' or 'sensor_data')"
            )
        try:
            qos_depth = int(qos_depth_raw)
        except ValueError as exc:
            raise ValueError(f"Invalid qos_depth {qos_depth_raw!r}") from exc
        if qos_depth <= 0:
            raise ValueError(f"qos_depth must be > 0, got {qos_depth}")
        qos_overrides_path = os.path.join(output_dir, f".{prefix}_{ts}_qos_overrides.yaml")
        sensor_topics = {lidar_topic, imu_topic, img_rec_topic}
        lines = []
        for t in topics:
            if t == "/tf_static":
                continue
            # Keep LivoNode odometry and dynamic /tf subscriptions RELIABLE.
            t_rel = rec_rel if t in sensor_topics else "reliable"
            lines.append(
                f"{t}:\n"
                f"  reliability: {t_rel}\n"
                f"  durability: volatile\n"
                f"  history: keep_last\n"
                f"  depth: {qos_depth}\n"
            )
        with open(qos_overrides_path, "w", encoding="utf-8") as f:
            f.writelines(lines)

    cmd = [
        "ros2",
        "bag",
        "record",
        "--storage",
        "mcap",
        "--output",
        bag_uri,
        "--max-bag-size",
        max_bag_size,
        "--max-cache-size",
        max_cache_size,
        "--qos-profile-overrides-path",
        qos_overrides_path,
    ]
    if compression and compression.lower() != "none":
        cmd.extend(["--compression-mode", "file", "--compression-format", compression])
    cmd.append("--topics")
    cmd.extend(topics)

    return [ExecuteProcess(cmd=cmd, output="screen")]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "output_dir",
                default_value="/mnt/nvme/bags",
                description="Parent directory for recorded MCAP bags.",
            ),
            DeclareLaunchArgument(
                "prefix",
                default_value="companion",
                description="Bag directory name prefix (<prefix>_<YYYYMMDD_HHMMSS>).",
            ),
            DeclareLaunchArgument(
                "namespace",
                default_value="",
                description="Optional ROS namespace of fast_livo node.",
            ),
            DeclareLaunchArgument(
                "lidar_topic",
                default_value="/livox/lidar",
                description="Raw LiDAR topic to record.",
            ),
            DeclareLaunchArgument(
                "imu_topic",
                default_value="/livox/imu",
                description="Raw IMU topic to record.",
            ),
            DeclareLaunchArgument(
                "image_topic",
                default_value="/left_camera/image",
                description="Camera topic to record (appends /compressed if image_transport:=compressed).",
            ),
            DeclareLaunchArgument(
                "image_transport",
                default_value="raw",
                description="'raw' or 'compressed'.",
            ),
            DeclareLaunchArgument(
                "record_imu_rate_odom",
                default_value="false",
                description="Also record <ns>/fast_livo/odometry/imu_rate.",
            ),
            DeclareLaunchArgument(
                "compression",
                default_value="none",
                description="MCAP compression format: 'none' (default, low CPU) or 'zstd'.",
            ),
            DeclareLaunchArgument(
                "sensor_qos",
                default_value="reliable",
                description="Default subscription reliability for recorded topics: 'reliable' or 'sensor_data'.",
            ),
            DeclareLaunchArgument(
                "qos_depth",
                default_value="1000",
                description="keep_last queue depth for recorded topics (prevents burst IMU drops).",
            ),
            DeclareLaunchArgument(
                "qos_profile_overrides_path",
                default_value="",
                description="Optional custom ros2 bag record QoS overrides YAML path.",
            ),
            DeclareLaunchArgument(
                "max_bag_size_bytes",
                default_value="2147483648",
                description="Split bag every N bytes (default 2 GiB).",
            ),
            DeclareLaunchArgument(
                "max_cache_size_bytes",
                default_value="104857600",
                description="Writer RAM cache cap in bytes (default 100 MiB for 8 GB Orin Nano).",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
