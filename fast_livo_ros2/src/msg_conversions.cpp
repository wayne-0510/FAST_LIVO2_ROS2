// SPDX-License-Identifier: GPL-2.0-only
#include "fast_livo_ros2/msg_conversions.hpp"

#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/imgcodecs.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <visualization_msgs/msg/marker.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>

namespace fast_livo_ros2
{

builtin_interfaces::msg::Time secToStamp(double t)
{
  builtin_interfaces::msg::Time stamp;
  if (!std::isfinite(t) || t <= 0.0)
  {
    return stamp;
  }
  double sec_d = std::floor(t);
  int64_t nsec = std::llround((t - sec_d) * 1e9);
  if (nsec >= 1000000000LL)
  {
    sec_d += 1.0;
    nsec -= 1000000000LL;
  }
  else if (nsec < 0)
  {
    sec_d -= 1.0;
    nsec += 1000000000LL;
  }
  stamp.sec = static_cast<int32_t>(sec_d);
  stamp.nanosec = static_cast<uint32_t>(nsec);
  return stamp;
}

fast_livo::ImuSample toImuSample(const sensor_msgs::msg::Imu &msg)
{
  fast_livo::ImuSample s;
  s.t = fast_livo::stampToSec(msg.header.stamp.sec, msg.header.stamp.nanosec);
  s.acc = Eigen::Vector3d(msg.linear_acceleration.x,
                          msg.linear_acceleration.y,
                          msg.linear_acceleration.z);
  s.gyr = Eigen::Vector3d(msg.angular_velocity.x,
                          msg.angular_velocity.y,
                          msg.angular_velocity.z);
  return s;
}

fast_livo::LidarScan preprocessLivox(const livox_ros_driver2::msg::CustomMsg &msg,
                                     fast_livo::Preprocess &pre)
{
  fast_livo::LivoxScan scan;
  scan.header_time = fast_livo::stampToSec(msg.header.stamp.sec, msg.header.stamp.nanosec);
  scan.timebase = msg.timebase;
  const size_t n = std::min<size_t>(msg.point_num, msg.points.size());
  scan.points.resize(n);
  for (size_t i = 0; i < n; ++i)
  {
    const auto &src = msg.points[i];
    scan.points[i] = fast_livo::LivoxPoint{
        src.offset_time, src.x, src.y, src.z, src.reflectivity, src.tag, src.line};
  }
  return pre.process(scan);
}

fast_livo::LidarScan preprocessPointCloud2(const sensor_msgs::msg::PointCloud2 &msg,
                                           fast_livo::Preprocess &pre)
{
  const double header_time = fast_livo::stampToSec(msg.header.stamp.sec, msg.header.stamp.nanosec);
  switch (pre.config().lidar_type)
  {
  case fast_livo::LidarType::Oust64:
  {
    pcl::PointCloud<ouster_ros::Point> pl_orig;
    pcl::fromROSMsg(msg, pl_orig);
    return pre.process(header_time, pl_orig);
  }
  case fast_livo::LidarType::Velo16:
  {
    pcl::PointCloud<velodyne_ros::Point> pl_orig;
    pcl::fromROSMsg(msg, pl_orig);
    return pre.process(header_time, pl_orig);
  }
  case fast_livo::LidarType::L515:
  {
    pcl::PointCloud<pcl::PointXYZRGB> pl_orig;
    pcl::fromROSMsg(msg, pl_orig);
    return pre.process(header_time, pl_orig);
  }
  case fast_livo::LidarType::Xt32:
  {
    pcl::PointCloud<xt32_ros::Point> pl_orig;
    pcl::fromROSMsg(msg, pl_orig);
    return pre.process(header_time, pl_orig);
  }
  case fast_livo::LidarType::Pandar128:
  {
    pcl::PointCloud<Pandar128_ros::Point> pl_orig;
    pcl::fromROSMsg(msg, pl_orig);
    return pre.process(header_time, pl_orig);
  }
  case fast_livo::LidarType::Robosense:
  {
    pcl::PointCloud<robosense_ros::Point> pl_orig;
    pcl::fromROSMsg(msg, pl_orig);
    return pre.process(header_time, pl_orig);
  }
  default:
  {
    std::cerr << "[ERROR] Error LiDAR Type: "
              << static_cast<int>(pre.config().lidar_type) << std::endl;
    fast_livo::LidarScan empty;
    empty.header_time = header_time;
    empty.points.reset(new fast_livo::PointCloud());
    return empty;
  }
  }
}

fast_livo::Image toImage(const sensor_msgs::msg::Image::ConstSharedPtr &msg)
{
  fast_livo::Image img;
  img.t = fast_livo::stampToSec(msg->header.stamp.sec, msg->header.stamp.nanosec);
  img.bgr = cv_bridge::toCvCopy(msg, "bgr8")->image;
  return img;
}

fast_livo::Image toImage(const sensor_msgs::msg::Image &msg)
{
  fast_livo::Image img;
  img.t = fast_livo::stampToSec(msg.header.stamp.sec, msg.header.stamp.nanosec);
  img.bgr = cv_bridge::toCvCopy(msg, "bgr8")->image;
  return img;
}

bool toCompressedImage(const sensor_msgs::msg::CompressedImage &msg, fast_livo::Image &out)
{
  cv::Mat decoded = cv::imdecode(cv::Mat(msg.data), cv::IMREAD_COLOR);
  if (decoded.empty())
  {
    return false;
  }
  out.t = fast_livo::stampToSec(msg.header.stamp.sec, msg.header.stamp.nanosec);
  out.bgr = decoded;
  return true;
}

StaticExtrinsics computeStaticExtrinsics(const fast_livo::ExtrinsicConfig &extrinsic)
{
  StaticExtrinsics out;
  // base (imu) -> lidar
  out.t_base_lidar = extrinsic.T_il;
  out.q_base_lidar = Eigen::Quaterniond(extrinsic.R_il).normalized();

  // base (imu) -> camera (does NOT modify extrinsic.R_cl)
  const Eigen::Matrix3d R_ci = extrinsic.R_cl * extrinsic.R_il.transpose();
  const Eigen::Vector3d P_ci = extrinsic.P_cl - R_ci * extrinsic.T_il;
  const Eigen::Matrix3d R_ic = R_ci.transpose();
  const Eigen::Vector3d t_ic = -R_ic * P_ci;
  out.t_base_camera = t_ic;
  out.q_base_camera = Eigen::Quaterniond(R_ic).normalized();
  return out;
}

visualization_msgs::msg::MarkerArray toPlanesMarkerArray(
    const std::vector<fast_livo::PlaneInfo> &planes,
    const std::string &frame_id,
    const builtin_interfaces::msg::Time &stamp)
{
  visualization_msgs::msg::MarkerArray arr;
  arr.markers.reserve(planes.size());
  for (const auto &p : planes)
  {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = frame_id;
    m.header.stamp = stamp;
    m.ns = "planes";
    m.id = p.id;
    m.type = visualization_msgs::msg::Marker::CYLINDER;
    m.action = visualization_msgs::msg::Marker::ADD;

    m.pose.position.x = p.center.x();
    m.pose.position.y = p.center.y();
    m.pose.position.z = p.center.z();

    const Eigen::Vector3d n =
        p.normal.squaredNorm() > 1e-24 ? p.normal.normalized() : Eigen::Vector3d::UnitZ();
    Eigen::Quaterniond q =
        Eigen::Quaterniond::FromTwoVectors(Eigen::Vector3d::UnitZ(), n);
    q.normalize();
    m.pose.orientation.x = q.x();
    m.pose.orientation.y = q.y();
    m.pose.orientation.z = q.z();
    m.pose.orientation.w = q.w();

    m.scale.x = 2.0 * static_cast<double>(p.radius);
    m.scale.y = 2.0 * static_cast<double>(p.radius);
    m.scale.z = 0.01;

    m.color.a = 0.4f;
    m.color.r = 0.2f;
    m.color.g = 0.8f;
    m.color.b = 0.2f;

    arr.markers.push_back(std::move(m));
  }
  return arr;
}

} // namespace fast_livo_ros2
