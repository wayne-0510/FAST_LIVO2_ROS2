# SPDX-License-Identifier: GPL-2.0-only
"""Launch file for fast_livo_ros2::LivoNode (standalone single-threaded container by default)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare

VALID_PROFILES = ("dev_eval", "companion_orin")


def _parse_bool(value: str, name: str) -> bool:
    low = value.strip().lower()
    if low in ("true", "1", "yes", "on"):
        return True
    if low in ("false", "0", "no", "off"):
        return False
    raise ValueError(f"Invalid boolean for '{name}': {value!r}")


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory("fast_livo_ros2")
    params_file = LaunchConfiguration("params_file").perform(context)
    profile = LaunchConfiguration("profile").perform(context).strip()
    profile_file = LaunchConfiguration("profile_file").perform(context).strip()
    use_composition = _parse_bool(
        LaunchConfiguration("use_composition").perform(context), "use_composition"
    )
    use_sim_time = _parse_bool(
        LaunchConfiguration("use_sim_time").perform(context), "use_sim_time"
    )
    rviz = _parse_bool(LaunchConfiguration("rviz").perform(context), "rviz")
    namespace = LaunchConfiguration("namespace").perform(context)
    lidar_topic = LaunchConfiguration("lidar_topic").perform(context)
    imu_topic = LaunchConfiguration("imu_topic").perform(context)
    image_topic = LaunchConfiguration("image_topic").perform(context)
    image_transport = LaunchConfiguration("image_transport").perform(context).strip()
    input_qos = LaunchConfiguration("input_qos").perform(context).strip()
    input_queue_depth_raw = LaunchConfiguration("input_queue_depth").perform(context).strip()
    frame_prefix = LaunchConfiguration("frame_prefix").perform(context)
    traj_out = LaunchConfiguration("trajectory_output_path").perform(context).strip()
    exact_out = LaunchConfiguration("exact_trajectory_output_path").perform(context).strip()
    timings_out = LaunchConfiguration("timings_output_path").perform(context).strip()
    imu_rate_odom_raw = LaunchConfiguration("uav_imu_rate_odom").perform(context).strip()

    if profile and profile_file:
        raise ValueError(
            "Launch arguments 'profile' and 'profile_file' are mutually exclusive"
        )
    resolved_profile_path = ""
    if profile:
        if profile not in VALID_PROFILES:
            raise ValueError(
                f"Invalid profile {profile!r} (expected one of {VALID_PROFILES})"
            )
        resolved_profile_path = os.path.join(
            pkg_share, "config", "profiles", f"{profile}.yaml"
        )
    elif profile_file:
        resolved_profile_path = profile_file

    overrides = {"use_sim_time": use_sim_time}
    if image_transport != "":
        overrides["image_transport"] = image_transport
    if input_qos != "":
        overrides["qos.input_qos"] = input_qos
    if input_queue_depth_raw != "":
        overrides["qos.input_queue_depth"] = int(input_queue_depth_raw)
    if frame_prefix != "":
        overrides["frames.frame_prefix"] = frame_prefix
    if traj_out != "":
        overrides["eval.trajectory_output_path"] = traj_out
    if exact_out != "":
        overrides["eval.exact_trajectory_output_path"] = exact_out
    if timings_out != "":
        overrides["eval.timings_output_path"] = timings_out
    if imu_rate_odom_raw != "":
        overrides["uav.imu_rate_odom"] = _parse_bool(imu_rate_odom_raw, "uav_imu_rate_odom")

    # Topic remappings follow ROS namespace; /tf and /tf_static stay global (Rule 5).
    remappings = [
        ("~/input/lidar", lidar_topic),
        ("~/input/imu", imu_topic),
        ("~/input/image", image_topic),
    ]

    parameters = [params_file]
    if resolved_profile_path:
        parameters.append(resolved_profile_path)
    parameters.append(overrides)

    actions = []
    if use_composition:
        actions.append(
            ComposableNodeContainer(
                name="fast_livo_container",
                namespace=namespace,
                package="rclcpp_components",
                executable="component_container",
                output="screen",
                emulate_tty=True,
                composable_node_descriptions=[
                    ComposableNode(
                        package="fast_livo_ros2",
                        plugin="fast_livo_ros2::LivoNode",
                        name="fast_livo",
                        namespace=namespace,
                        parameters=parameters,
                        remappings=remappings,
                    )
                ],
            )
        )
    else:
        actions.append(
            Node(
                package="fast_livo_ros2",
                executable="fast_livo_node",
                name="fast_livo",
                namespace=namespace,
                output="screen",
                emulate_tty=True,
                parameters=parameters,
                remappings=remappings,
            )
        )

    if rviz:
        rviz_config = os.path.join(pkg_share, "rviz", "fast_livo.rviz")
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["-d", rviz_config],
                parameters=[{"use_sim_time": use_sim_time}],
                output="screen",
            )
        )

    return actions


def generate_launch_description():
    default_params = PathJoinSubstitution(
        [FindPackageShare("fast_livo_ros2"), "config", "avia.yaml"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params,
                description="Path to ROS 2 base parameter YAML file.",
            ),
            DeclareLaunchArgument(
                "profile",
                default_value="",
                description="Optional built-in profile overlay: 'dev_eval' or 'companion_orin'.",
            ),
            DeclareLaunchArgument(
                "profile_file",
                default_value="",
                description="Optional path to custom profile overlay YAML (mutually exclusive with 'profile').",
            ),
            DeclareLaunchArgument(
                "frame_prefix",
                default_value="",
                description="Optional override for frames.frame_prefix (e.g., 'uav1/').",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="false",
                description="Launch RViz2 with rviz/fast_livo.rviz.",
            ),
            DeclareLaunchArgument(
                "use_composition",
                default_value="true",
                description="Load LivoNode in a standalone single-threaded component_container.",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use /clock simulated time (requires ros2 bag play --clock if true).",
            ),
            DeclareLaunchArgument(
                "namespace",
                default_value="",
                description="Optional ROS namespace.",
            ),
            DeclareLaunchArgument(
                "lidar_topic",
                default_value="/livox/lidar",
                description="Remap target for ~/input/lidar.",
            ),
            DeclareLaunchArgument(
                "imu_topic",
                default_value="/livox/imu",
                description="Remap target for ~/input/imu.",
            ),
            DeclareLaunchArgument(
                "image_topic",
                default_value="/left_camera/image",
                description="Remap target for ~/input/image.",
            ),
            DeclareLaunchArgument(
                "image_transport",
                default_value="",
                description="Optional override for image_transport ('raw' or 'compressed').",
            ),
            DeclareLaunchArgument(
                "input_qos",
                default_value="",
                description="Optional override for qos.input_qos ('reliable' or 'sensor_data').",
            ),
            DeclareLaunchArgument(
                "input_queue_depth",
                default_value="",
                description="Optional override for qos.input_queue_depth (KeepLast depth).",
            ),
            DeclareLaunchArgument(
                "trajectory_output_path",
                default_value="",
                description="Optional TUM-9 trajectory output path.",
            ),
            DeclareLaunchArgument(
                "exact_trajectory_output_path",
                default_value="",
                description="Optional exact 17-digit trajectory output path.",
            ),
            DeclareLaunchArgument(
                "timings_output_path",
                default_value="",
                description="Optional per-step timings CSV output path.",
            ),
            DeclareLaunchArgument(
                "uav_imu_rate_odom",
                default_value="",
                description="Optional override for uav.imu_rate_odom ('true'/'false').",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
