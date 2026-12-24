# SPDX-License-Identifier: GPL-2.0-only
"""Preset launch file for NTU VIRAL / eee01 dataset."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare("fast_livo_ros2")
    base_launch = PathJoinSubstitution([pkg_share, "launch", "fast_livo.launch.py"])
    default_params = PathJoinSubstitution([pkg_share, "config", "ntu_viral.yaml"])

    return LaunchDescription(
        [
            DeclareLaunchArgument("profile", default_value=""),
            DeclareLaunchArgument("profile_file", default_value=""),
            DeclareLaunchArgument("frame_prefix", default_value=""),
            DeclareLaunchArgument("rviz", default_value="false"),
            DeclareLaunchArgument("use_composition", default_value="true"),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("namespace", default_value=""),
            DeclareLaunchArgument("image_transport", default_value=""),
            DeclareLaunchArgument("input_qos", default_value=""),
            DeclareLaunchArgument("input_queue_depth", default_value=""),
            DeclareLaunchArgument("uav_imu_rate_odom", default_value=""),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(base_launch),
                launch_arguments={
                    "params_file": default_params,
                    "lidar_topic": "/os1_cloud_node1/points",
                    "imu_topic": "/imu/imu",
                    "image_topic": "/left/image_raw",
                    "profile": LaunchConfiguration("profile"),
                    "profile_file": LaunchConfiguration("profile_file"),
                    "frame_prefix": LaunchConfiguration("frame_prefix"),
                    "rviz": LaunchConfiguration("rviz"),
                    "use_composition": LaunchConfiguration("use_composition"),
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                    "namespace": LaunchConfiguration("namespace"),
                    "image_transport": LaunchConfiguration("image_transport"),
                    "input_qos": LaunchConfiguration("input_qos"),
                    "input_queue_depth": LaunchConfiguration("input_queue_depth"),
                    "uav_imu_rate_odom": LaunchConfiguration("uav_imu_rate_odom"),
                }.items(),
            ),
        ]
    )
