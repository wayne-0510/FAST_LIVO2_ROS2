// SPDX-License-Identifier: GPL-2.0-only
// fast_livo_core: ROS-agnostic data types exchanged between the estimator and its adapters.
// See docs/architecture.md. No ROS header may be included from fast_livo_core.
#pragma once

#include <Eigen/Core>

static_assert(EIGEN_DEFAULT_ALIGN_BYTES == 16,
              "fast_livo_core requires 16-byte Eigen alignment (no AVX); "
              "do not compile consumers with -march=native (use -march=nehalem or omit -march)");
#include <cstdint>
#include <memory>
#include <optional>
#include <opencv2/core.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <vector>

namespace fast_livo
{

// All times are seconds (double) in the sensor clock, as in upstream (header.stamp.toSec()).
using Time = double;

// Matches ROS 1 ros::Time::toSec() formula exactly; avoids the 1-ulp divergence from
// rclcpp::Time(stamp).seconds() (ns / 1e9) at ~1.6e9 s timestamps.
inline Time stampToSec(int32_t sec, uint32_t nsec) noexcept
{
  return static_cast<double>(sec) + 1e-9 * static_cast<double>(nsec);
}

// Upstream point type: curvature carries the per-point time offset from the scan start in ms.
using Point = pcl::PointXYZINormal;
using PointCloud = pcl::PointCloud<Point>;
using PointCloudPtr = PointCloud::Ptr;
using PointCloudRgb = pcl::PointCloud<pcl::PointXYZRGB>;
// Cross-distro alias: boost::shared_ptr on PCL 1.10 (Noetic), std::shared_ptr on PCL 1.14 (Jazzy).
using PointCloudRgbPtr = PointCloudRgb::Ptr;

// Replaces sensor_msgs::Imu inside the core (upstream MeasureGroup::imu).
struct ImuSample
{
  Time t = 0.0;
  Eigen::Vector3d acc = Eigen::Vector3d::Zero(); // as delivered by the driver (MID-360: g)
  Eigen::Vector3d gyr = Eigen::Vector3d::Zero(); // rad/s
};

// A LiDAR scan after preprocessing (blind / downsample / per-point time in curvature).
struct LidarScan
{
  Time header_time = 0.0; // scan start time
  PointCloudPtr points;
};

struct Image
{
  Time t = 0.0;  // raw sensor header stamp; img_time_offset is applied inside core addImage()
  cv::Mat bgr;   // 8UC3
};

// Upstream EKF_STATE: which update a synced package triggered.
enum class Stage
{
  Wait,
  Lio,
  Vio,
  Lo
};

// Mirrors upstream StatesGroup (19-dim error state). Kept field-compatible for the equivalence check.
struct NavState
{
  Time t = 0.0;
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity(); // world <- imu
  Eigen::Vector3d p = Eigen::Vector3d::Zero();
  Eigen::Vector3d v = Eigen::Vector3d::Zero();
  Eigen::Vector3d bg = Eigen::Vector3d::Zero();
  Eigen::Vector3d ba = Eigen::Vector3d::Zero();
  Eigen::Vector3d g = Eigen::Vector3d::Zero();
  double inv_expo = 1.0;
  Eigen::Matrix<double, 19, 19> cov = Eigen::Matrix<double, 19, 19>::Identity();
};

struct StepTimings
{
  double total_ms = 0.0;
  double lio_ms = 0.0;
  double vio_ms = 0.0;
  double map_update_ms = 0.0;
};

struct PlaneInfo
{
  int id = 0;
  Eigen::Vector3d center = Eigen::Vector3d::Zero();
  Eigen::Vector3d normal = Eigen::Vector3d::Zero();
  Eigen::Vector3d x_normal = Eigen::Vector3d::Zero();
  Eigen::Vector3d y_normal = Eigen::Vector3d::Zero();
  float min_eigen_value = 0.0f;
  float mid_eigen_value = 0.0f;
  float max_eigen_value = 0.0f;
  float radius = 0.0f;
  int layer = 0;
};

struct StepDiagnostics
{
  int lidar_points = 0;
  int effect_points = 0;
  int vio_points = 0;
  Time img_capture_time = 0.0;
  Time last_lio_time = 0.0;
};

// Output of one processed package. Heavy members are filled only if requested (OutputRequest).
struct StepResult
{
  Stage stage = Stage::Wait;
  NavState state;
  StepTimings timings;
  PointCloudPtr scan_world;                   // registered scan (LIO stage)
  PointCloudRgbPtr scan_world_rgb;            // colored scan (VIO stage)
  PointCloudPtr effect_points;                // points used in the LIO update
  PointCloudPtr visual_submap;                // visual map points used in the VIO update
  cv::Mat image_rgb;                          // annotated image (VIO stage)
  std::vector<PlaneInfo> planes;              // voxel map planes
  std::optional<StepDiagnostics> diagnostics; // per-step counts and timestamps
};

// Adapters set this before step() so the core skips work nobody consumes.
struct OutputRequest
{
  bool scan_world = true;
  bool scan_world_rgb = false;
  bool effect_points = false;
  bool visual_submap = false;
  bool image_rgb = false;
  bool planes = false;
  bool diagnostics = false;
};

} // namespace fast_livo
