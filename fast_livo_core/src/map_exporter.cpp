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

#include "map_exporter.h"

#include <utils/so3_math.h>

#include <Eigen/Geometry>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <opencv2/imgcodecs.hpp>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <sstream>

namespace fs = std::filesystem;

namespace fast_livo
{

MapExporter::MapExporter(const Config &cfg, std::shared_ptr<Logger> logger)
    : write_debug_files_(cfg.debug.write_debug_files),
      pcd_save_en_(cfg.pcd_save.pcd_save_en),
      pcd_save_type_(cfg.pcd_save.type),
      pcd_save_interval_(cfg.pcd_save.interval),
      filter_size_pcd_(cfg.pcd_save.filter_size_pcd),
      colmap_output_en_(cfg.pcd_save.colmap_output_en),
      img_en_(cfg.common.img_en != 0),
      img_save_en_(cfg.image_save.img_save_en),
      img_save_interval_(cfg.image_save.interval),
      output_dir_(cfg.output_dir),
      logger_(std::move(logger)),
      pcl_wait_save_(new PointCloudXYZRGB()),
      pcl_wait_save_intensity_(new PointCloudXYZI())
{
  if (output_dir_.empty())
  {
    return;
  }

  if (write_debug_files_)
  {
    ensureDir(output_dir_);
    fout_pre_.open((fs::path(output_dir_) / "mat_pre.txt").string(), std::ios::out);
    fout_out_.open((fs::path(output_dir_) / "mat_out.txt").string(), std::ios::out);
  }

  if (pcd_save_en_)
  {
    const fs::path pcd_dir = fs::path(output_dir_) / "pcd";
    ensureDir(pcd_dir.string());
    fout_lidar_pos_.open((pcd_dir / "lidar_poses.txt").string(), std::ios::out);
  }

  if (img_save_en_)
  {
    const fs::path img_dir = fs::path(output_dir_) / "image";
    ensureDir(img_dir.string());
    fout_visual_pos_.open((img_dir / "image_poses.txt").string(), std::ios::out);
  }
}

void MapExporter::ensureDir(const std::string &dir) const
{
  if (dir.empty()) return;
  std::error_code ec;
  fs::create_directories(dir, ec);
  if (ec && logger_)
  {
    logger_->log(LogLevel::Warn, "MapExporter: failed to create directory '" + dir + "': " + ec.message());
  }
}

void MapExporter::writeMatPre(double dt_from_first_lidar, const StatesGroup &state)
{
  if (!fout_pre_.is_open()) return;
  const V3D euler_cur = RotMtoEuler(state.rot_end);
  fout_pre_ << std::setw(20) << dt_from_first_lidar << " " << euler_cur.transpose() * 57.3 << " "
            << state.pos_end.transpose() << " " << state.vel_end.transpose() << " " << state.bias_g.transpose() << " "
            << state.bias_a.transpose() << " " << V3D(state.inv_expo_time, 0, 0).transpose() << std::endl;
}

void MapExporter::writeMatOut(double dt_from_first_lidar, const StatesGroup &state, size_t undistort_points_count)
{
  if (!fout_out_.is_open()) return;
  const V3D euler_cur = RotMtoEuler(state.rot_end);
  fout_out_ << std::setw(20) << dt_from_first_lidar << " " << euler_cur.transpose() * 57.3 << " "
            << state.pos_end.transpose() << " " << state.vel_end.transpose() << " " << state.bias_g.transpose() << " "
            << state.bias_a.transpose() << " " << V3D(state.inv_expo_time, 0, 0).transpose() << " "
            << undistort_points_count << std::endl;
}

void MapExporter::onStep(EKF_STATE step_stage,
                         bool is_livo_mode,
                         double update_time,
                         const StatesGroup &state,
                         const M3D &extR,
                         const V3D &extT,
                         const PointCloudXYZI::Ptr &feats_undistort,
                         const PointCloudXYZI::Ptr &pcl_w_wait_pub,
                         const PointCloudXYZRGB::Ptr &laser_cloud_world_rgb,
                         const cv::Mat &img_rgb)
{
  if (!pcd_save_en_ && !img_save_en_) return;

  std::stringstream ss_time;
  ss_time << std::fixed << std::setprecision(6) << update_time;

  if (pcd_save_en_)
  {
    switch (pcd_save_type_)
    {
    case 0: // world frame
      if (is_livo_mode)
      {
        if (laser_cloud_world_rgb) *pcl_wait_save_ += *laser_cloud_world_rgb;
      }
      else
      {
        if (pcl_w_wait_pub) *pcl_wait_save_intensity_ += *pcl_w_wait_pub;
      }
      if (step_stage == LIO || step_stage == LO) scan_wait_num_++;
      break;

    case 1: // body frame
      if (step_stage == LIO || step_stage == LO)
      {
        if (feats_undistort)
        {
          const int size = static_cast<int>(feats_undistort->points.size());
          PointCloudXYZI::Ptr laser_cloud_body(new PointCloudXYZI(size, 1));
          for (int i = 0; i < size; i++)
          {
            const PointType &pi = feats_undistort->points[i];
            const V3D p_body_lidar(pi.x, pi.y, pi.z);
            const V3D p_body_imu(extR * p_body_lidar + extT);
            PointType &po = laser_cloud_body->points[i];
            po.x = p_body_imu(0);
            po.y = p_body_imu(1);
            po.z = p_body_imu(2);
            po.intensity = pi.intensity;
          }
          *pcl_wait_save_intensity_ += *laser_cloud_body;
          scan_wait_num_++;
          if (logger_)
          {
            logger_->log(LogLevel::Info,
                         "save body frame points: " + std::to_string(pcl_wait_save_intensity_->points.size()));
          }
        }
      }
      pcd_save_interval_ = 1;
      break;

    default:
      pcd_save_interval_ = 1;
      scan_wait_num_++;
      break;
    }

    if ((pcl_wait_save_->size() > 0 || pcl_wait_save_intensity_->size() > 0) &&
        pcd_save_interval_ > 0 && scan_wait_num_ >= pcd_save_interval_ && !output_dir_.empty())
    {
      const fs::path pcd_dir = fs::path(output_dir_) / "pcd";
      ensureDir(pcd_dir.string());
      const std::string all_points_dir = (pcd_dir / (ss_time.str() + ".pcd")).string();

      pcl::PCDWriter pcd_writer;
      if (logger_)
      {
        logger_->log(LogLevel::Info, "current scan saved to " + all_points_dir);
      }
      if (pcl_wait_save_->points.size() > 0)
      {
        pcd_writer.writeBinary(all_points_dir, *pcl_wait_save_);
        PointCloudXYZRGB().swap(*pcl_wait_save_);
      }
      if (pcl_wait_save_intensity_->points.size() > 0)
      {
        pcd_writer.writeBinary(all_points_dir, *pcl_wait_save_intensity_);
        PointCloudXYZI().swap(*pcl_wait_save_intensity_);
      }
      scan_wait_num_ = 0;
    }

    if ((step_stage == LIO || step_stage == LO) && fout_lidar_pos_.is_open())
    {
      const Eigen::Quaterniond q(state.rot_end);
      fout_lidar_pos_ << std::fixed << std::setprecision(6);
      fout_lidar_pos_ << update_time << " " << state.pos_end[0] << " " << state.pos_end[1] << " "
                      << state.pos_end[2] << " " << q.x() << " " << q.y() << " " << q.z() << " " << q.w()
                      << " " << std::endl;
    }
  }

  if (img_save_en_ && step_stage == VIO && !output_dir_.empty())
  {
    img_wait_num_++;
    if (img_save_interval_ > 0 && img_wait_num_ >= img_save_interval_)
    {
      const fs::path img_dir = fs::path(output_dir_) / "image";
      ensureDir(img_dir.string());
      if (!img_rgb.empty())
      {
        cv::imwrite((img_dir / (ss_time.str() + ".png")).string(), img_rgb);
      }
      if (fout_visual_pos_.is_open())
      {
        const Eigen::Quaterniond q(state.rot_end);
        fout_visual_pos_ << std::fixed << std::setprecision(6);
        fout_visual_pos_ << update_time << " " << state.pos_end[0] << " " << state.pos_end[1] << " "
                         << state.pos_end[2] << " " << q.x() << " " << q.y() << " " << q.z() << " " << q.w()
                         << std::endl;
      }
      img_wait_num_ = 0;
    }
  }
}

bool MapExporter::saveMap(const std::string &directory) const
{
  const bool has_points =
      (pcl_wait_save_ && pcl_wait_save_->points.size() > 0) ||
      (pcl_wait_save_intensity_ && pcl_wait_save_intensity_->points.size() > 0);
  if (!pcd_save_en_ || directory.empty() || !has_points || pcd_save_interval_ >= 0)
  {
    return false;
  }

  const fs::path pcd_dir = fs::path(directory) / "pcd";
  ensureDir(pcd_dir.string());

  const std::string raw_points_dir = (pcd_dir / "all_raw_points.pcd").string();
  const std::string downsampled_points_dir = (pcd_dir / "all_downsampled_points.pcd").string();
  pcl::PCDWriter pcd_writer;

  if (img_en_)
  {
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr downsampled_cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
    pcl::VoxelGrid<pcl::PointXYZRGB> voxel_filter;
    voxel_filter.setInputCloud(pcl_wait_save_);
    voxel_filter.setLeafSize(filter_size_pcd_, filter_size_pcd_, filter_size_pcd_);
    voxel_filter.filter(*downsampled_cloud);

    pcd_writer.writeBinary(raw_points_dir, *pcl_wait_save_);
    if (logger_)
    {
      logger_->log(LogLevel::Info,
                   "Raw point cloud data saved to: " + raw_points_dir +
                       " with point count: " + std::to_string(pcl_wait_save_->points.size()));
    }

    pcd_writer.writeBinary(downsampled_points_dir, *downsampled_cloud);
    if (logger_)
    {
      logger_->log(LogLevel::Info,
                   "Downsampled point cloud data saved to: " + downsampled_points_dir +
                       " with point count after filtering: " + std::to_string(downsampled_cloud->points.size()));
    }

    if (colmap_output_en_)
    {
      const fs::path colmap_sparse_dir = fs::path(directory) / "colmap" / "sparse" / "0";
      ensureDir(colmap_sparse_dir.string());
      std::ofstream fout_points((colmap_sparse_dir / "points3D.txt").string(), std::ios::out);
      if (fout_points.is_open())
      {
        fout_points << "# 3D point list with one line of data per point\n";
        fout_points << "#  POINT_ID, X, Y, Z, R, G, B, ERROR\n";
        for (size_t i = 0; i < downsampled_cloud->size(); ++i)
        {
          const auto &point = downsampled_cloud->points[i];
          fout_points << i << " " << std::fixed << std::setprecision(6) << point.x << " " << point.y << " "
                      << point.z << " " << static_cast<int>(point.r) << " " << static_cast<int>(point.g) << " "
                      << static_cast<int>(point.b) << " " << 0 << std::endl;
        }
      }
    }
  }
  else
  {
    pcd_writer.writeBinary(raw_points_dir, *pcl_wait_save_intensity_);
    if (logger_)
    {
      logger_->log(LogLevel::Info,
                   "Raw point cloud data saved to: " + raw_points_dir +
                       " with point count: " + std::to_string(pcl_wait_save_intensity_->points.size()));
    }
  }

  return true;
}

} // namespace fast_livo
