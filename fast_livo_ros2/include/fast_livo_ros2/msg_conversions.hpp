// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "fast_livo/core/config.h"
#include "fast_livo/core/preprocess.h"
#include "fast_livo/core/types.h"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <string>
#include <vector>

namespace fast_livo_ros2
{

struct StaticExtrinsics
{
  Eigen::Vector3d t_base_lidar = Eigen::Vector3d::Zero();
  Eigen::Quaterniond q_base_lidar = Eigen::Quaterniond::Identity();
  Eigen::Vector3d t_base_camera = Eigen::Vector3d::Zero();
  Eigen::Quaterniond q_base_camera = Eigen::Quaterniond::Identity();
};

builtin_interfaces::msg::Time secToStamp(double t);

fast_livo::ImuSample toImuSample(const sensor_msgs::msg::Imu &msg);

fast_livo::LidarScan preprocessLivox(const livox_ros_driver2::msg::CustomMsg &msg,
                                     fast_livo::Preprocess &pre);

fast_livo::LidarScan preprocessPointCloud2(const sensor_msgs::msg::PointCloud2 &msg,
                                           fast_livo::Preprocess &pre);

fast_livo::Image toImage(const sensor_msgs::msg::Image::ConstSharedPtr &msg);
fast_livo::Image toImage(const sensor_msgs::msg::Image &msg);

bool toCompressedImage(const sensor_msgs::msg::CompressedImage &msg, fast_livo::Image &out);

StaticExtrinsics computeStaticExtrinsics(const fast_livo::ExtrinsicConfig &extrinsic);

visualization_msgs::msg::MarkerArray toPlanesMarkerArray(
    const std::vector<fast_livo::PlaneInfo> &planes,
    const std::string &frame_id,
    const builtin_interfaces::msg::Time &stamp);

} // namespace fast_livo_ros2
