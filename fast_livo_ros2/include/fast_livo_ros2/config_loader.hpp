// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "fast_livo/core/config.h"

#include <rclcpp/node.hpp>

#include <string>
#include <vector>

namespace fast_livo_ros2
{

struct Ros2AdapterParams
{
  std::string frame_prefix; // validated & applied once in config_loader
  std::string frame_odom = "odom";
  std::string frame_base = "base_link";
  std::string frame_lidar = "lidar_link";
  std::string frame_camera = "camera_optical_frame";

  int path_max_poses = 0; // 0 = unlimited (as upstream); >0 = keep latest N poses
  int path_stride = 1;    // >=1; append 1 of every stride LIO/LO poses

  std::string input_qos = "reliable";
  int input_queue_depth = 1000;
  int queue_warn_size = 2000;

  std::string image_transport = "raw";

  std::string offline_lidar_topic = "/livox/lidar";
  std::string offline_imu_topic = "/livox/imu";
  std::string offline_image_topic = "/left_camera/image";

  std::string eval_trajectory_output_path;
  std::string eval_exact_trajectory_output_path;
  std::string eval_timings_output_path;
};

void makeDefaultConfigAndAdapter(fast_livo::Config &cfg, Ros2AdapterParams &adapter);

void loadConfigFromRos2Yaml(const std::string &path,
                            fast_livo::Config &cfg,
                            Ros2AdapterParams &adapter,
                            const std::string &node_name = "fast_livo");

void loadConfigFromRos2Yaml(const std::string &base_path,
                            const std::vector<std::string> &override_paths,
                            fast_livo::Config &cfg,
                            Ros2AdapterParams &adapter,
                            const std::string &node_name = "fast_livo");

void declareAndLoadConfig(rclcpp::Node &node,
                          fast_livo::Config &cfg,
                          Ros2AdapterParams &adapter);

} // namespace fast_livo_ros2
