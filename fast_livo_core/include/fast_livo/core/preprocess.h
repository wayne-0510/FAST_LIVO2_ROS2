/*
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/
// Modified for FAST_LIVO2_ROS2, December 2026. Based on include/preprocess.h of FAST-LIVO2 @ 0d2c034:
// ROS removed, new interface.

// fast_livo_core: ROS-agnostic LiDAR preprocessing seam.
// No ROS header may be included from fast_livo_core.
//
// Threading contract: Preprocess is NOT thread-safe (mirrors upstream mutable scratch buffers
// such as pl_buff[128]). The adapter should own one instance on the LiDAR callback thread with
// a mutually-exclusive callback group.
//
// Livox note: MID-360 / Avia CustomMsg expects driver xfer_format = 1 (raw LivoxScan fields).
#pragma once

#include "fast_livo/core/config.h"
#include "fast_livo/core/types.h"

#include <cstdint>
#include <memory>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <vector>

/*** Velodyne ***/
namespace velodyne_ros
{
struct EIGEN_ALIGN16 Point
{
  PCL_ADD_POINT4D;
  float intensity;
  float time;
  std::uint16_t ring;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
} // namespace velodyne_ros
POINT_CLOUD_REGISTER_POINT_STRUCT(velodyne_ros::Point,
                                  (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)(float, time, time)(std::uint16_t, ring, ring))
/****************/

/*** Ouster ***/
namespace ouster_ros
{
struct EIGEN_ALIGN16 Point
{
  PCL_ADD_POINT4D;
  float intensity;
  std::uint32_t t;
  std::uint16_t reflectivity;
  uint8_t ring;
  std::uint16_t ambient;
  std::uint32_t range;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
} // namespace ouster_ros
POINT_CLOUD_REGISTER_POINT_STRUCT(ouster_ros::Point, (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)
                                  (std::uint32_t, t, t)(std::uint16_t, reflectivity,
                                                        reflectivity)(std::uint8_t, ring, ring)(std::uint16_t, ambient, ambient)(std::uint32_t, range, range))
/****************/

/*** Hesai_XT32 ***/
namespace xt32_ros
{
struct EIGEN_ALIGN16 Point
{
  PCL_ADD_POINT4D;
  float intensity;
  double timestamp;
  std::uint16_t ring;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
} // namespace xt32_ros
POINT_CLOUD_REGISTER_POINT_STRUCT(xt32_ros::Point,
                                  (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)(double, timestamp, timestamp)(std::uint16_t, ring, ring))
/*****************/

/*** Hesai_Pandar128 ***/
namespace Pandar128_ros
{
struct EIGEN_ALIGN16 Point
{
  PCL_ADD_POINT4D;
  uint8_t intensity;
  double timestamp;
  uint16_t ring;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
} // namespace Pandar128_ros
POINT_CLOUD_REGISTER_POINT_STRUCT(Pandar128_ros::Point,
                                  (float, x, x)(float, y, y)(float, z, z)(std::uint8_t, intensity, intensity)(double, timestamp, timestamp)(std::uint16_t, ring, ring))
/*****************/

/*** Robosense_Airy ***/
namespace robosense_ros
{
struct EIGEN_ALIGN16 Point
{
  PCL_ADD_POINT4D;
  float intensity;
  double timestamp;
  uint16_t ring;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
} // namespace robosense_ros
POINT_CLOUD_REGISTER_POINT_STRUCT(robosense_ros::Point,
                                  (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)(double, timestamp, timestamp)(std::uint16_t, ring, ring))
/*****************/

namespace fast_livo
{

// ROS-free equivalent of livox_ros_driver(2)::CustomPoint.
struct LivoxPoint
{
  std::uint32_t offset_time = 0;
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
  std::uint8_t reflectivity = 0;
  std::uint8_t tag = 0;
  std::uint8_t line = 0;
};

// ROS-free equivalent of livox_ros_driver(2)::CustomMsg (xfer_format = 1).
struct LivoxScan
{
  Time header_time = 0.0;
  std::uint64_t timebase = 0;
  std::vector<LivoxPoint> points;
};

class Preprocess
{
public:
  explicit Preprocess(const PreprocessConfig &config);
  ~Preprocess();
  Preprocess(const Preprocess &) = delete;
  Preprocess &operator=(const Preprocess &) = delete;

  LidarScan process(const LivoxScan &scan);
  LidarScan process(Time header_time, const pcl::PointCloud<ouster_ros::Point> &cloud);
  LidarScan process(Time header_time, const pcl::PointCloud<velodyne_ros::Point> &cloud);
  LidarScan process(Time header_time, const pcl::PointCloud<xt32_ros::Point> &cloud);
  LidarScan process(Time header_time, const pcl::PointCloud<Pandar128_ros::Point> &cloud);
  LidarScan process(Time header_time, const pcl::PointCloud<robosense_ros::Point> &cloud);
  LidarScan process(Time header_time, const pcl::PointCloud<pcl::PointXYZRGB> &cloud);

  const PreprocessConfig &config() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace fast_livo
