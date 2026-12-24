/*
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/
// Modified for FAST_LIVO2_ROS2, December 2026. Based on src/LIVMapper.cpp of FAST-LIVO2 @ 0d2c034:
// file output moved to its own class.

#ifndef FAST_LIVO_INTERNAL_MAP_EXPORTER_H_
#define FAST_LIVO_INTERNAL_MAP_EXPORTER_H_

#include "common_lib.h"
#include "fast_livo/core/config.h"
#include "fast_livo/core/logger.h"

#include <fstream>
#include <memory>
#include <opencv2/core.hpp>
#include <string>

namespace fast_livo
{

// Encapsulates all optional disk I/O previously spread across LIVMapper.cpp:
//   - debug.write_debug_files -> <output_dir>/mat_pre.txt, mat_out.txt
//   - pcd_save.pcd_save_en    -> <output_dir>/pcd/{lidar_poses.txt, <t>.pcd, all_raw_points.pcd, all_downsampled_points.pcd}
//   - pcd_save.colmap_output_en -> <output_dir>/colmap/sparse/0/points3D.txt
//   - image_save.img_save_en  -> <output_dir>/image/{image_poses.txt, <t>.png}
// Uses std::filesystem::create_directories; zero system() calls.
class MapExporter
{
public:
  MapExporter(const Config &cfg, std::shared_ptr<Logger> logger);
  ~MapExporter() = default;

  void writeMatPre(double dt_from_first_lidar, const StatesGroup &state);
  void writeMatOut(double dt_from_first_lidar, const StatesGroup &state, size_t undistort_points_count);

  // Called once per LIO/LO/VIO step inside handleLIO/handleVIO (mirrors LIVMapper::publish_frame_world save block).
  void onStep(EKF_STATE step_stage,
              bool is_livo_mode,
              double update_time,
              const StatesGroup &state,
              const M3D &extR,
              const V3D &extT,
              const PointCloudXYZI::Ptr &feats_undistort,
              const PointCloudXYZI::Ptr &pcl_w_wait_pub,
              const PointCloudXYZRGB::Ptr &laser_cloud_world_rgb,
              const cv::Mat &img_rgb);

  // Saves accumulated clouds when pcd_save_en && interval < 0 and non-empty.
  // Returns true if files were written, false otherwise.
  bool saveMap(const std::string &directory) const;

private:
  void ensureDir(const std::string &dir) const;

  bool write_debug_files_ = false;
  bool pcd_save_en_ = false;
  int pcd_save_type_ = 0;
  int pcd_save_interval_ = -1;
  double filter_size_pcd_ = 0.5;
  bool colmap_output_en_ = false;
  bool img_en_ = true;
  bool img_save_en_ = false;
  int img_save_interval_ = 1;
  std::string output_dir_;
  std::shared_ptr<Logger> logger_;

  int scan_wait_num_ = 0; // per instance; replaces upstream static scan_wait_num in LIVMapper::publish_frame_world
  int img_wait_num_ = 0;  // per instance; replaces upstream static img_wait_num in LIVMapper::publish_frame_world

  PointCloudXYZRGB::Ptr pcl_wait_save_;
  PointCloudXYZI::Ptr pcl_wait_save_intensity_;

  std::ofstream fout_pre_;
  std::ofstream fout_out_;
  std::ofstream fout_lidar_pos_;
  std::ofstream fout_visual_pos_;
};

} // namespace fast_livo

#endif // FAST_LIVO_INTERNAL_MAP_EXPORTER_H_
