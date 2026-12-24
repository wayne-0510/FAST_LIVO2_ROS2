// SPDX-License-Identifier: GPL-2.0-only
// fast_livo_core: one plain struct for every upstream parameter.
// Filled by the ROS 2 node (declare_parameter), the ROS 1 wrapper (rosparam) or the offline
// runner (YAML). Field names follow the upstream YAML keys so configs map 1:1:
//   extrin_calib.{extrinsic_T,extrinsic_R,Pcl,Rcl} -> ExtrinsicConfig.{T_il,R_il,P_cl,R_cl}
//   uav.*    -> UavConfig
//   camera.* -> CameraConfig
#pragma once

#include <Eigen/Core>
#include <string>
#include <vector>

namespace fast_livo
{

enum class SlamMode
{
  OnlyLo = 0,
  OnlyLio = 1,
  Livo = 2
};

enum class LidarType
{
  Avia = 1, // Livox CustomMsg (Avia, MID-360)
  Velo16 = 2,
  Oust64 = 3,
  L515 = 4,
  Xt32 = 5,
  Pandar128 = 6,
  Robosense = 7
};

struct CommonConfig
{
  int img_en = 1;
  int lidar_en = 1;
  bool ros_driver_bug_fix = false; // upstream ros_driver_fix_en
};

struct ExtrinsicConfig
{
  Eigen::Vector3d T_il = Eigen::Vector3d::Zero();     // extrin_calib/extrinsic_T  (imu <- lidar)
  Eigen::Matrix3d R_il = Eigen::Matrix3d::Identity(); // extrin_calib/extrinsic_R
  Eigen::Vector3d P_cl = Eigen::Vector3d::Zero();     // extrin_calib/Pcl          (camera <- lidar)
  Eigen::Matrix3d R_cl = Eigen::Matrix3d::Identity(); // extrin_calib/Rcl
};

struct TimeOffsetConfig
{
  double imu_time_offset = 0.0;
  double img_time_offset = 0.0;
  double lidar_time_offset = 0.0;
  double exposure_time_init = 0.0;
};

struct PreprocessConfig
{
  LidarType lidar_type = LidarType::Avia;
  int scan_line = 6;
  double blind = 0.8;
  int point_filter_num = 3;
  double filter_size_surf = 0.5;
  bool feature_extract_enabled = false;
  bool hilti_en = false; // dataset hack, kept for parity with upstream
};

struct ImuConfig
{
  bool imu_en = true;
  int imu_int_frame = 3;
  double acc_cov = 0.5;
  double gyr_cov = 0.3;
  bool gravity_est_en = true;
  bool ba_bg_est_en = true;
};

struct UavConfig
{
  bool imu_rate_odom = false;
  bool gravity_align_en = false;
};

struct LioConfig
{
  int max_iterations = 5;
  double dept_err = 0.02;
  double beam_err = 0.05;
  double min_eigen_value = 0.0025;
  double voxel_size = 0.5;
  int max_layer = 2;
  int max_points_num = 50;
  std::vector<int> layer_init_num{5, 5, 5, 5, 5};
  double sigma_num = 3.0;
};

struct LocalMapConfig
{
  bool map_sliding_en = false;
  int half_map_size = 100;
  double sliding_thresh = 8.0;
};

struct VioConfig
{
  int max_iterations = 5;
  double img_point_cov = 100.0;
  int patch_size = 8;
  int patch_pyrimid_level = 4;
  bool normal_en = true;
  bool raycast_en = false;
  bool inverse_composition_en = false;
  bool exposure_estimate_en = true;
  // Not in upstream: keep LiDAR points behind the camera out of the visual map. They are never used, but slow
  // every frame down more and more. Matters for 360 degree LiDARs. Changes the trajectory slightly.
  bool reject_points_behind_camera = false;
  double inv_expo_cov = 0.1;
  double outlier_threshold = 1000.0;
  int grid_size = 5;
  int grid_n_height = 17; // critical when grid_size <= 10
};

struct PublishConfig
{
  bool dense_map_en = false;
  int pub_scan_num = 1;
  double blind_rgb_points = 0.01;
  bool pub_effect_point_en = false;
  bool pub_plane_en = false;
};

struct PcdSaveConfig
{
  bool pcd_save_en = false;
  int type = 0;
  int interval = -1;
  double filter_size_pcd = 0.5;
  bool colmap_output_en = false;
};

struct ImageSaveConfig
{
  bool img_save_en = false;
  int interval = 1;
};

struct DebugConfig
{
  double plot_time = -10.0;
  int frame_cnt = 6;
  bool write_debug_files = false;
};

// Camera intrinsics.
struct CameraConfig
{
  std::string model = "Pinhole"; // Pinhole | EquidistantCamera
  int width = 0;
  int height = 0;
  double scale = 1.0;
  double fx = 0.0, fy = 0.0, cx = 0.0, cy = 0.0;
  std::vector<double> distortion; // d0..d3
};

struct Config
{
  SlamMode slamMode() const
  {
    return (common.img_en && common.lidar_en) ? SlamMode::Livo
           : (imu.imu_en ? SlamMode::OnlyLio : SlamMode::OnlyLo);
  }

  CommonConfig common;
  ExtrinsicConfig extrinsic;
  TimeOffsetConfig time_offset;
  PreprocessConfig preprocess;
  ImuConfig imu;
  UavConfig uav;
  LioConfig lio;
  LocalMapConfig local_map;
  VioConfig vio;
  PublishConfig publish;
  PcdSaveConfig pcd_save;
  ImageSaveConfig image_save;
  DebugConfig debug;
  CameraConfig camera;
  std::string output_dir;
  int num_threads = 4; // replaces the compile-time MP_PROC_NUM cap; 1 for equivalence runs
};

} // namespace fast_livo
