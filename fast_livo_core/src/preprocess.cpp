/*
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/
// Modified for FAST_LIVO2_ROS2, December 2026. Based on src/preprocess.cpp of FAST-LIVO2 @ 0d2c034:
// ROS removed, new interface; the computations are unchanged.

// fast_livo_core: ROS-agnostic LiDAR preprocessing implementation.
// Numerically frozen verbatim port of upstream FAST-LIVO2 src/preprocess.cpp @ 0d2c034.
// No ROS headers and no common_lib.h may be included here.
#include "fast_livo/core/preprocess.h"

#include <Eigen/Core>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <vector>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace fast_livo
{

namespace
{

inline double steadyNowSec()
{
  using namespace std::chrono;
  return duration_cast<duration<double>>(steady_clock::now().time_since_epoch()).count();
}

enum LiDARFeature
{
  Nor,
  Poss_Plane,
  Real_Plane,
  Edge_Jump,
  Edge_Plane,
  Wire,
  ZeroPoint
};

enum Surround
{
  Prev,
  Next
};

enum E_jump
{
  Nr_nor,
  Nr_zero,
  Nr_180,
  Nr_inf,
  Nr_blind
};

struct orgtype
{
  double range;
  double dista;
  double angle[2];
  double intersect;
  E_jump edj[2];
  LiDARFeature ftype;
  orgtype()
  {
    range = 0;
    edj[Prev] = Nr_nor;
    edj[Next] = Nr_nor;
    ftype = Nor;
    intersect = 2;
  }
};

constexpr int kMaxLineNum = 64;

} // namespace

struct Preprocess::Impl
{
  PreprocessConfig config;
  PointCloud pl_full, pl_corn, pl_surf;
  PointCloud pl_buff[128];         // maximum 128 line lidar
  std::vector<orgtype> typess[128]; // maximum 128 line lidar

  LidarType lidar_type = LidarType::Avia;
  int point_filter_num = 1;
  int N_SCANS = 6;
  double blind = 0.01;
  double blind_sqr = 0.0001;
  bool feature_enabled = false;
  bool given_offset_time = false;

  // per instance; previously function-local statics in avia_handler (preprocess.cpp:136-137).
  int feat_extract_count_ = 0;
  double feat_extract_time_ = 0.0;

  int group_size = 8;
  double disA = 0.0, disB = 0.0, inf_bound = 0.0;
  double limit_maxmid = 0.0, limit_midmin = 0.0, limit_maxmin = 0.0;
  double p2l_ratio = 0.0;
  double jump_up_limit = 0.0, jump_down_limit = 0.0;
  double cos160 = 0.0;
  double edgea = 0.0, edgeb = 0.0;
  double smallp_intersect = 0.0, smallp_ratio = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;

  explicit Impl(const PreprocessConfig &cfg)
      : config(cfg),
        lidar_type(cfg.lidar_type),
        point_filter_num(cfg.point_filter_num),
        N_SCANS(cfg.scan_line),
        blind(cfg.blind),
        blind_sqr(cfg.blind * cfg.blind),
        feature_enabled(cfg.feature_extract_enabled)
  {
    inf_bound = 10;
    group_size = 8;
    disA = 0.01;
    disB = 0.1;
    p2l_ratio = 225;
    limit_maxmid = 6.25;
    limit_midmin = 6.25;
    limit_maxmin = 3.24;
    jump_up_limit = 170.0;
    jump_down_limit = 8.0;
    cos160 = 160.0;
    edgea = 2;
    edgeb = 0.1;
    smallp_intersect = 172.5;
    smallp_ratio = 1.2;
    given_offset_time = false;

    jump_up_limit = std::cos(jump_up_limit / 180 * M_PI);
    jump_down_limit = std::cos(jump_down_limit / 180 * M_PI);
    cos160 = std::cos(cos160 / 180 * M_PI);
    smallp_intersect = std::cos(smallp_intersect / 180 * M_PI);
  }

  void avia_handler(const LivoxScan &scan)
  {
    pl_surf.clear();
    pl_corn.clear();
    pl_full.clear();
    (void)steadyNowSec();
    int plsize = static_cast<int>(scan.points.size());
    if (plsize == 0) return;

    pl_corn.reserve(plsize);
    pl_surf.reserve(plsize);
    pl_full.resize(plsize);

    for (int i = 0; i < N_SCANS; i++)
    {
      pl_buff[i].clear();
      pl_buff[i].reserve(plsize);
    }
    unsigned int valid_num = 0;

    if (feature_enabled)
    {
      for (unsigned int i = 1; i < static_cast<unsigned int>(plsize); i++)
      {
        if ((scan.points[i].line < N_SCANS) && ((scan.points[i].tag & 0x30) == 0x10))
        {
          pl_full[i].x = scan.points[i].x;
          pl_full[i].y = scan.points[i].y;
          pl_full[i].z = scan.points[i].z;
          pl_full[i].intensity = scan.points[i].reflectivity;
          pl_full[i].curvature = scan.points[i].offset_time / float(1000000); // use curvature as time of each laser points

          if ((std::abs(pl_full[i].x - pl_full[i - 1].x) > 1e-7) || (std::abs(pl_full[i].y - pl_full[i - 1].y) > 1e-7) ||
              (std::abs(pl_full[i].z - pl_full[i - 1].z) > 1e-7))
          {
            pl_buff[scan.points[i].line].push_back(pl_full[i]);
          }
        }
      }
      feat_extract_count_++;
      double t0 = steadyNowSec();
      for (int j = 0; j < N_SCANS; j++)
      {
        if (pl_buff[j].size() <= 5) continue;
        PointCloud &pl = pl_buff[j];
        plsize = static_cast<int>(pl.size());
        std::vector<orgtype> &types = typess[j];
        types.clear();
        types.resize(plsize);
        plsize--;
        for (unsigned int i = 0; i < static_cast<unsigned int>(plsize); i++)
        {
          types[i].range = pl[i].x * pl[i].x + pl[i].y * pl[i].y;
          vx = pl[i].x - pl[i + 1].x;
          vy = pl[i].y - pl[i + 1].y;
          vz = pl[i].z - pl[i + 1].z;
          types[i].dista = vx * vx + vy * vy + vz * vz;
        }
        types[plsize].range = pl[plsize].x * pl[plsize].x + pl[plsize].y * pl[plsize].y;
        give_feature(pl, types);
      }
      feat_extract_time_ += steadyNowSec() - t0;
    }
    else
    {
      for (unsigned int i = 0; i < static_cast<unsigned int>(plsize); i++)
      {
        if (scan.points[i].line < N_SCANS)
        {
          valid_num++;

          pl_full[i].x = scan.points[i].x;
          pl_full[i].y = scan.points[i].y;
          pl_full[i].z = scan.points[i].z;
          pl_full[i].intensity = scan.points[i].reflectivity;
          pl_full[i].curvature = scan.points[i].offset_time / float(1000000); // use curvature as time of each laser points

          if (i == 0)
            pl_full[i].curvature = std::fabs(pl_full[i].curvature) < 1.0 ? pl_full[i].curvature : 0.0;
          else
          {
            pl_full[i].curvature = std::fabs(pl_full[i].curvature - pl_full[i - 1].curvature) < 1.0
                                       ? pl_full[i].curvature
                                       : pl_full[i - 1].curvature + 0.004166667f; // float(100/24000)
          }

          if (valid_num % point_filter_num == 0)
          {
            if (pl_full[i].x * pl_full[i].x + pl_full[i].y * pl_full[i].y + pl_full[i].z * pl_full[i].z >= blind_sqr)
            {
              pl_surf.push_back(pl_full[i]);
            }
          }
        }
      }
    }
  }

  void l515_handler(const pcl::PointCloud<pcl::PointXYZRGB> &pl_orig)
  {
    pl_surf.clear();
    pl_corn.clear();
    pl_full.clear();
    int plsize = static_cast<int>(pl_orig.size());
    if (plsize == 0) return;
    pl_corn.reserve(plsize);
    pl_surf.reserve(plsize);

    for (size_t i = 0; i < pl_orig.points.size(); i++)
    {
      if (static_cast<int>(i) % point_filter_num != 0) continue;

      double range = pl_orig.points[i].x * pl_orig.points[i].x + pl_orig.points[i].y * pl_orig.points[i].y + pl_orig.points[i].z * pl_orig.points[i].z;

      if (range < blind_sqr) continue;

      Point added_pt;
      added_pt.x = pl_orig.points[i].x;
      added_pt.y = pl_orig.points[i].y;
      added_pt.z = pl_orig.points[i].z;
      added_pt.normal_x = pl_orig.points[i].r;
      added_pt.normal_y = pl_orig.points[i].g;
      added_pt.normal_z = pl_orig.points[i].b;

      added_pt.curvature = 0.0;
      pl_surf.points.push_back(added_pt);
    }
  }

  void oust64_handler(const pcl::PointCloud<ouster_ros::Point> &pl_orig)
  {
    pl_surf.clear();
    pl_corn.clear();
    pl_full.clear();
    int plsize = static_cast<int>(pl_orig.size());
    if (plsize == 0) return;
    pl_corn.reserve(plsize);
    pl_surf.reserve(plsize);
    if (feature_enabled)
    {
      for (int i = 0; i < N_SCANS; i++)
      {
        pl_buff[i].clear();
        pl_buff[i].reserve(plsize);
      }

      for (unsigned int i = 0; i < static_cast<unsigned int>(plsize); i++)
      {
        double range =
            pl_orig.points[i].x * pl_orig.points[i].x + pl_orig.points[i].y * pl_orig.points[i].y + pl_orig.points[i].z * pl_orig.points[i].z;
        if (range < blind_sqr) continue;
        Point added_pt;
        added_pt.x = pl_orig.points[i].x;
        added_pt.y = pl_orig.points[i].y;
        added_pt.z = pl_orig.points[i].z;
        added_pt.intensity = pl_orig.points[i].intensity;
        added_pt.normal_x = 0;
        added_pt.normal_y = 0;
        added_pt.normal_z = 0;
        double yaw_angle = std::atan2(added_pt.y, added_pt.x) * 57.3;
        if (yaw_angle >= 180.0) yaw_angle -= 360.0;
        if (yaw_angle <= -180.0) yaw_angle += 360.0;

        added_pt.curvature = pl_orig.points[i].t / 1e6;
        if (pl_orig.points[i].ring < N_SCANS) { pl_buff[pl_orig.points[i].ring].push_back(added_pt); }
      }

      for (int j = 0; j < N_SCANS; j++)
      {
        PointCloud &pl = pl_buff[j];
        int linesize = static_cast<int>(pl.size());
        if (linesize < 2) continue;
        std::vector<orgtype> &types = typess[j];
        types.clear();
        types.resize(linesize);
        linesize--;
        for (unsigned int i = 0; i < static_cast<unsigned int>(linesize); i++)
        {
          types[i].range = std::sqrt(pl[i].x * pl[i].x + pl[i].y * pl[i].y);
          vx = pl[i].x - pl[i + 1].x;
          vy = pl[i].y - pl[i + 1].y;
          vz = pl[i].z - pl[i + 1].z;
          types[i].dista = vx * vx + vy * vy + vz * vz;
        }
        types[linesize].range = std::sqrt(pl[linesize].x * pl[linesize].x + pl[linesize].y * pl[linesize].y);
        give_feature(pl, types);
      }
    }
    else
    {
      for (size_t i = 0; i < pl_orig.points.size(); i++)
      {
        if (static_cast<int>(i) % point_filter_num != 0) continue;

        double range =
            pl_orig.points[i].x * pl_orig.points[i].x + pl_orig.points[i].y * pl_orig.points[i].y + pl_orig.points[i].z * pl_orig.points[i].z;

        if (range < blind_sqr) continue;

        Point added_pt;
        added_pt.x = pl_orig.points[i].x;
        added_pt.y = pl_orig.points[i].y;
        added_pt.z = pl_orig.points[i].z;
        added_pt.intensity = pl_orig.points[i].intensity;
        added_pt.normal_x = 0;
        added_pt.normal_y = 0;
        added_pt.normal_z = 0;
        double yaw_angle = std::atan2(added_pt.y, added_pt.x) * 57.3;
        if (yaw_angle >= 180.0) yaw_angle -= 360.0;
        if (yaw_angle <= -180.0) yaw_angle += 360.0;

        added_pt.curvature = pl_orig.points[i].t / 1e6;

        pl_surf.points.push_back(added_pt);
      }
      std::sort(pl_surf.points.begin(), pl_surf.points.end(), [](const Point &a, const Point &b) {
        return a.curvature < b.curvature;
      });
    }
  }

  void velodyne_handler(const pcl::PointCloud<velodyne_ros::Point> &pl_orig)
  {
    pl_surf.clear();
    pl_corn.clear();
    pl_full.clear();

    int plsize = static_cast<int>(pl_orig.points.size());
    if (plsize == 0) return;
    pl_surf.reserve(plsize);

    bool is_first[kMaxLineNum];
    double yaw_fp[kMaxLineNum] = {0};     // yaw of first scan point
    double omega_l = 3.61;                // scan angular velocity
    float yaw_last[kMaxLineNum] = {0.0};  // yaw of last scan point
    float time_last[kMaxLineNum] = {0.0}; // last offset time

    if (pl_orig.points[plsize - 1].time > 0) { given_offset_time = true; }
    else
    {
      given_offset_time = false;
      std::memset(is_first, true, sizeof(is_first));
      double yaw_first = std::atan2(pl_orig.points[0].y, pl_orig.points[0].x) * 57.29578;
      double yaw_end = yaw_first;
      int layer_first = pl_orig.points[0].ring;
      for (unsigned int i = plsize - 1; i > 0; i--)
      {
        if (pl_orig.points[i].ring == layer_first)
        {
          yaw_end = std::atan2(pl_orig.points[i].y, pl_orig.points[i].x) * 57.29578;
          break;
        }
      }
      (void)yaw_end;
    }

    if (feature_enabled)
    {
      for (int i = 0; i < N_SCANS; i++)
      {
        pl_buff[i].clear();
        pl_buff[i].reserve(plsize);
      }

      for (int i = 0; i < plsize; i++)
      {
        Point added_pt;
        added_pt.normal_x = 0;
        added_pt.normal_y = 0;
        added_pt.normal_z = 0;
        int layer = pl_orig.points[i].ring;
        if (layer >= N_SCANS) continue;
        added_pt.x = pl_orig.points[i].x;
        added_pt.y = pl_orig.points[i].y;
        added_pt.z = pl_orig.points[i].z;
        added_pt.intensity = pl_orig.points[i].intensity;
        added_pt.curvature = pl_orig.points[i].time / 1000.0; // units: ms

        if (!given_offset_time)
        {
          double yaw_angle = std::atan2(added_pt.y, added_pt.x) * 57.2957;
          if (is_first[layer])
          {
            yaw_fp[layer] = yaw_angle;
            is_first[layer] = false;
            added_pt.curvature = 0.0;
            yaw_last[layer] = yaw_angle;
            time_last[layer] = added_pt.curvature;
            continue;
          }

          if (yaw_angle <= yaw_fp[layer]) { added_pt.curvature = (yaw_fp[layer] - yaw_angle) / omega_l; }
          else { added_pt.curvature = (yaw_fp[layer] - yaw_angle + 360.0) / omega_l; }

          if (added_pt.curvature < time_last[layer]) added_pt.curvature += 360.0 / omega_l;

          yaw_last[layer] = yaw_angle;
          time_last[layer] = added_pt.curvature;
        }

        pl_buff[layer].points.push_back(added_pt);
      }

      for (int j = 0; j < N_SCANS; j++)
      {
        PointCloud &pl = pl_buff[j];
        int linesize = static_cast<int>(pl.size());
        if (linesize < 2) continue;
        std::vector<orgtype> &types = typess[j];
        types.clear();
        types.resize(linesize);
        linesize--;
        for (unsigned int i = 0; i < static_cast<unsigned int>(linesize); i++)
        {
          types[i].range = std::sqrt(pl[i].x * pl[i].x + pl[i].y * pl[i].y);
          vx = pl[i].x - pl[i + 1].x;
          vy = pl[i].y - pl[i + 1].y;
          vz = pl[i].z - pl[i + 1].z;
          types[i].dista = vx * vx + vy * vy + vz * vz;
        }
        types[linesize].range = std::sqrt(pl[linesize].x * pl[linesize].x + pl[linesize].y * pl[linesize].y);
        give_feature(pl, types);
      }
    }
    else
    {
      for (int i = 0; i < plsize; i++)
      {
        Point added_pt;
        added_pt.normal_x = 0;
        added_pt.normal_y = 0;
        added_pt.normal_z = 0;
        added_pt.x = pl_orig.points[i].x;
        added_pt.y = pl_orig.points[i].y;
        added_pt.z = pl_orig.points[i].z;
        added_pt.intensity = pl_orig.points[i].intensity;
        added_pt.curvature = pl_orig.points[i].time / 1000.0;

        if (!given_offset_time)
        {
          int layer = pl_orig.points[i].ring;
          double yaw_angle = std::atan2(added_pt.y, added_pt.x) * 57.2957;

          if (is_first[layer])
          {
            yaw_fp[layer] = yaw_angle;
            is_first[layer] = false;
            added_pt.curvature = 0.0;
            yaw_last[layer] = yaw_angle;
            time_last[layer] = added_pt.curvature;
            continue;
          }

          if (yaw_angle <= yaw_fp[layer]) { added_pt.curvature = (yaw_fp[layer] - yaw_angle) / omega_l; }
          else { added_pt.curvature = (yaw_fp[layer] - yaw_angle + 360.0) / omega_l; }

          if (added_pt.curvature < time_last[layer]) added_pt.curvature += 360.0 / omega_l;

          yaw_last[layer] = yaw_angle;
          time_last[layer] = added_pt.curvature;
        }

        if (i % point_filter_num == 0)
        {
          if (added_pt.x * added_pt.x + added_pt.y * added_pt.y + added_pt.z * added_pt.z > blind_sqr)
          {
            pl_surf.points.push_back(added_pt);
          }
        }
      }
    }
  }

  void Pandar128_handler(const pcl::PointCloud<Pandar128_ros::Point> &pl_orig)
  {
    pl_surf.clear();

    int plsize = static_cast<int>(pl_orig.points.size());
    if (plsize == 0) return;
    pl_surf.reserve(plsize);

    double time_head = pl_orig.points[0].timestamp;
    for (int i = 0; i < plsize; i++)
    {
      Point added_pt;
      added_pt.normal_x = 0;
      added_pt.normal_y = 0;
      added_pt.normal_z = 0;
      added_pt.x = pl_orig.points[i].x;
      added_pt.y = pl_orig.points[i].y;
      added_pt.z = pl_orig.points[i].z;
      added_pt.intensity = static_cast<float>(pl_orig.points[i].intensity) / 255.0f;
      added_pt.curvature = (pl_orig.points[i].timestamp - time_head) * 1000.f;

      if (i % point_filter_num == 0)
      {
        if (added_pt.x * added_pt.x + added_pt.y * added_pt.y + added_pt.z * added_pt.z > blind_sqr)
        {
          pl_surf.points.push_back(added_pt);
        }
      }
    }

    auto comparePoints = [](const Point &a, const Point &b) -> bool {
      return a.curvature < b.curvature;
    };

    std::sort(pl_surf.points.begin(), pl_surf.points.end(), comparePoints);
  }

  void xt32_handler(const pcl::PointCloud<xt32_ros::Point> &pl_orig)
  {
    pl_surf.clear();
    pl_corn.clear();
    pl_full.clear();

    int plsize = static_cast<int>(pl_orig.points.size());
    if (plsize == 0) return;
    pl_surf.reserve(plsize);

    bool is_first[kMaxLineNum];
    double yaw_fp[kMaxLineNum] = {0};     // yaw of first scan point
    double omega_l = 3.61;                // scan angular velocity
    float yaw_last[kMaxLineNum] = {0.0};  // yaw of last scan point
    float time_last[kMaxLineNum] = {0.0}; // last offset time

    if (pl_orig.points[plsize - 1].timestamp > 0) { given_offset_time = true; }
    else
    {
      given_offset_time = false;
      std::memset(is_first, true, sizeof(is_first));
      double yaw_first = std::atan2(pl_orig.points[0].y, pl_orig.points[0].x) * 57.29578;
      double yaw_end = yaw_first;
      int layer_first = pl_orig.points[0].ring;
      for (unsigned int i = plsize - 1; i > 0; i--)
      {
        if (pl_orig.points[i].ring == layer_first)
        {
          yaw_end = std::atan2(pl_orig.points[i].y, pl_orig.points[i].x) * 57.29578;
          break;
        }
      }
      (void)yaw_end;
    }

    double time_head = pl_orig.points[0].timestamp;

    if (feature_enabled)
    {
      for (int i = 0; i < N_SCANS; i++)
      {
        pl_buff[i].clear();
        pl_buff[i].reserve(plsize);
      }

      for (int i = 0; i < plsize; i++)
      {
        Point added_pt;
        added_pt.normal_x = 0;
        added_pt.normal_y = 0;
        added_pt.normal_z = 0;
        int layer = pl_orig.points[i].ring;
        if (layer >= N_SCANS) continue;
        added_pt.x = pl_orig.points[i].x;
        added_pt.y = pl_orig.points[i].y;
        added_pt.z = pl_orig.points[i].z;
        added_pt.intensity = pl_orig.points[i].intensity;
        added_pt.curvature = pl_orig.points[i].timestamp / 1000.0; // units: ms

        if (!given_offset_time)
        {
          double yaw_angle = std::atan2(added_pt.y, added_pt.x) * 57.2957;
          if (is_first[layer])
          {
            yaw_fp[layer] = yaw_angle;
            is_first[layer] = false;
            added_pt.curvature = 0.0;
            yaw_last[layer] = yaw_angle;
            time_last[layer] = added_pt.curvature;
            continue;
          }

          if (yaw_angle <= yaw_fp[layer]) { added_pt.curvature = (yaw_fp[layer] - yaw_angle) / omega_l; }
          else { added_pt.curvature = (yaw_fp[layer] - yaw_angle + 360.0) / omega_l; }

          if (added_pt.curvature < time_last[layer]) added_pt.curvature += 360.0 / omega_l;

          yaw_last[layer] = yaw_angle;
          time_last[layer] = added_pt.curvature;
        }

        pl_buff[layer].points.push_back(added_pt);
      }

      for (int j = 0; j < N_SCANS; j++)
      {
        PointCloud &pl = pl_buff[j];
        int linesize = static_cast<int>(pl.size());
        if (linesize < 2) continue;
        std::vector<orgtype> &types = typess[j];
        types.clear();
        types.resize(linesize);
        linesize--;
        for (unsigned int i = 0; i < static_cast<unsigned int>(linesize); i++)
        {
          types[i].range = std::sqrt(pl[i].x * pl[i].x + pl[i].y * pl[i].y);
          vx = pl[i].x - pl[i + 1].x;
          vy = pl[i].y - pl[i + 1].y;
          vz = pl[i].z - pl[i + 1].z;
          types[i].dista = vx * vx + vy * vy + vz * vz;
        }
        types[linesize].range = std::sqrt(pl[linesize].x * pl[linesize].x + pl[linesize].y * pl[linesize].y);
        give_feature(pl, types);
      }
    }
    else
    {
      for (int i = 0; i < plsize; i++)
      {
        Point added_pt;
        added_pt.normal_x = 0;
        added_pt.normal_y = 0;
        added_pt.normal_z = 0;
        added_pt.x = pl_orig.points[i].x;
        added_pt.y = pl_orig.points[i].y;
        added_pt.z = pl_orig.points[i].z;
        added_pt.intensity = pl_orig.points[i].intensity;
        added_pt.curvature = (pl_orig.points[i].timestamp - time_head) * 1000.f;

        if (i % point_filter_num == 0)
        {
          if (added_pt.x * added_pt.x + added_pt.y * added_pt.y + added_pt.z * added_pt.z > blind_sqr)
          {
            pl_surf.points.push_back(added_pt);
          }
        }
      }
    }
  }

  void robosense_handler(const pcl::PointCloud<robosense_ros::Point> &pl_orig)
  {
    pl_surf.clear();

    int plsize = static_cast<int>(pl_orig.size());
    if (plsize == 0) return;
    pl_surf.reserve(plsize);

    double time_head = pl_orig.points[0].timestamp;
    for (int i = 0; i < plsize; ++i)
    {
      if (i % point_filter_num != 0) continue;

      const auto &pt = pl_orig.points[i];
      const double x = pt.x, y = pt.y, z = pt.z;
      const double dist_sqr = x * x + y * y + z * z;
      const bool is_valid = (dist_sqr >= blind_sqr) && !std::isnan(x) && !std::isnan(y) && !std::isnan(z);
      if (!is_valid) continue;

      Point added_pt;
      added_pt.normal_x = 0;
      added_pt.normal_y = 0;
      added_pt.normal_z = 0;
      added_pt.x = pt.x;
      added_pt.y = pt.y;
      added_pt.z = pt.z;
      added_pt.intensity = pt.intensity;
      added_pt.curvature = (pt.timestamp - time_head) * 1000.0;
      pl_surf.points.push_back(added_pt);
    }
    std::sort(pl_surf.points.begin(), pl_surf.points.end(), [](const Point &a, const Point &b) {
      return a.curvature < b.curvature;
    });
  }

  void give_feature(PointCloud &pl, std::vector<orgtype> &types)
  {
    int plsize = static_cast<int>(pl.size());
    int plsize2;
    if (plsize == 0)
    {
      return;
    }
    unsigned int head = 0;

    while (head < static_cast<unsigned int>(plsize) && types[head].range < blind_sqr)
    {
      head++;
    }
    if (head >= static_cast<unsigned int>(plsize)) return;

    // Surf
    plsize2 = (plsize > group_size) ? (plsize - group_size) : 0;

    Eigen::Vector3d curr_direct(Eigen::Vector3d::Zero());
    Eigen::Vector3d last_direct(Eigen::Vector3d::Zero());

    unsigned int i_nex = 0, i2;
    unsigned int last_i = 0;
    unsigned int last_i_nex = 0;
    int last_state = 0;
    int plane_type;

    for (unsigned int i = head; i < static_cast<unsigned int>(plsize2); i++)
    {
      if (types[i].range < blind_sqr) { continue; }

      i2 = i;

      plane_type = plane_judge(pl, types, i, i_nex, curr_direct);

      if (plane_type == 1)
      {
        for (unsigned int j = i; j <= i_nex; j++)
        {
          if (j != i && j != i_nex) { types[j].ftype = Real_Plane; }
          else { types[j].ftype = Poss_Plane; }
        }

        if (last_state == 1 && last_direct.norm() > 0.1)
        {
          double mod = last_direct.transpose() * curr_direct;
          if (mod > -0.707 && mod < 0.707) { types[i].ftype = Edge_Plane; }
          else { types[i].ftype = Real_Plane; }
        }

        i = i_nex - 1;
        last_state = 1;
      }
      else
      {
        i = i_nex;
        last_state = 0;
      }

      last_i = i2;
      last_i_nex = i_nex;
      last_direct = curr_direct;
      (void)last_i;
      (void)last_i_nex;
    }

    plsize2 = plsize > 3 ? plsize - 3 : 0;
    for (unsigned int i = head + 3; i < static_cast<unsigned int>(plsize2); i++)
    {
      if (types[i].range < blind_sqr || types[i].ftype >= Real_Plane) { continue; }

      if (types[i - 1].dista < 1e-16 || types[i].dista < 1e-16) { continue; }

      Eigen::Vector3d vec_a(pl[i].x, pl[i].y, pl[i].z);
      Eigen::Vector3d vecs[2];

      for (int j = 0; j < 2; j++)
      {
        int m = -1;
        if (j == 1) { m = 1; }

        if (types[i + m].range < blind_sqr)
        {
          if (types[i].range > inf_bound) { types[i].edj[j] = Nr_inf; }
          else { types[i].edj[j] = Nr_blind; }
          continue;
        }

        vecs[j] = Eigen::Vector3d(pl[i + m].x, pl[i + m].y, pl[i + m].z);
        vecs[j] = vecs[j] - vec_a;

        types[i].angle[j] = vec_a.dot(vecs[j]) / vec_a.norm() / vecs[j].norm();
        if (types[i].angle[j] < jump_up_limit) { types[i].edj[j] = Nr_180; }
        else if (types[i].angle[j] > jump_down_limit) { types[i].edj[j] = Nr_zero; }
      }

      types[i].intersect = vecs[Prev].dot(vecs[Next]) / vecs[Prev].norm() / vecs[Next].norm();
      if (types[i].edj[Prev] == Nr_nor && types[i].edj[Next] == Nr_zero && types[i].dista > 0.0225 && types[i].dista > 4 * types[i - 1].dista)
      {
        if (types[i].intersect > cos160)
        {
          if (edge_jump_judge(pl, types, i, Prev)) { types[i].ftype = Edge_Jump; }
        }
      }
      else if (types[i].edj[Prev] == Nr_zero && types[i].edj[Next] == Nr_nor && types[i - 1].dista > 0.0225 && types[i - 1].dista > 4 * types[i].dista)
      {
        if (types[i].intersect > cos160)
        {
          if (edge_jump_judge(pl, types, i, Next)) { types[i].ftype = Edge_Jump; }
        }
      }
      else if (types[i].edj[Prev] == Nr_nor && types[i].edj[Next] == Nr_inf)
      {
        if (edge_jump_judge(pl, types, i, Prev)) { types[i].ftype = Edge_Jump; }
      }
      else if (types[i].edj[Prev] == Nr_inf && types[i].edj[Next] == Nr_nor)
      {
        if (edge_jump_judge(pl, types, i, Next)) { types[i].ftype = Edge_Jump; }
      }
      else if (types[i].edj[Prev] > Nr_nor && types[i].edj[Next] > Nr_nor)
      {
        if (types[i].ftype == Nor) { types[i].ftype = Wire; }
      }
    }

    plsize2 = plsize - 1;
    double ratio;
    for (unsigned int i = head + 1; i < static_cast<unsigned int>(plsize2); i++)
    {
      if (types[i].range < blind_sqr || types[i - 1].range < blind_sqr || types[i + 1].range < blind_sqr) { continue; }

      if (types[i - 1].dista < 1e-8 || types[i].dista < 1e-8) { continue; }

      if (types[i].ftype == Nor)
      {
        if (types[i - 1].dista > types[i].dista) { ratio = types[i - 1].dista / types[i].dista; }
        else { ratio = types[i].dista / types[i - 1].dista; }

        if (types[i].intersect < smallp_intersect && ratio < smallp_ratio)
        {
          if (types[i - 1].ftype == Nor) { types[i - 1].ftype = Real_Plane; }
          if (types[i + 1].ftype == Nor) { types[i + 1].ftype = Real_Plane; }
          types[i].ftype = Real_Plane;
        }
      }
    }

    int last_surface = -1;
    for (unsigned int j = head; j < static_cast<unsigned int>(plsize); j++)
    {
      if (types[j].ftype == Poss_Plane || types[j].ftype == Real_Plane)
      {
        if (last_surface == -1) { last_surface = static_cast<int>(j); }

        if (j == static_cast<unsigned int>(last_surface + point_filter_num - 1))
        {
          Point ap;
          ap.x = pl[j].x;
          ap.y = pl[j].y;
          ap.z = pl[j].z;
          ap.curvature = pl[j].curvature;
          pl_surf.push_back(ap);

          last_surface = -1;
        }
      }
      else
      {
        if (types[j].ftype == Edge_Jump || types[j].ftype == Edge_Plane) { pl_corn.push_back(pl[j]); }
        if (last_surface != -1)
        {
          Point ap;
          for (unsigned int k = static_cast<unsigned int>(last_surface); k < j; k++)
          {
            ap.x += pl[k].x;
            ap.y += pl[k].y;
            ap.z += pl[k].z;
            ap.curvature += pl[k].curvature;
          }
          ap.x /= (j - last_surface);
          ap.y /= (j - last_surface);
          ap.z /= (j - last_surface);
          ap.curvature /= (j - last_surface);
          pl_surf.push_back(ap);
        }
        last_surface = -1;
      }
    }
  }

  int plane_judge(const PointCloud &pl, std::vector<orgtype> &types, unsigned int i_cur, unsigned int &i_nex, Eigen::Vector3d &curr_direct)
  {
    double group_dis = disA * types[i_cur].range + disB;
    group_dis = group_dis * group_dis;

    double two_dis = 0.0;
    std::vector<double> disarr;
    disarr.reserve(20);

    for (i_nex = i_cur; i_nex < i_cur + group_size; i_nex++)
    {
      if (types[i_nex].range < blind_sqr)
      {
        curr_direct.setZero();
        return 2;
      }
      disarr.push_back(types[i_nex].dista);
    }

    for (;;)
    {
      if ((i_cur >= pl.size()) || (i_nex >= pl.size())) break;

      if (types[i_nex].range < blind_sqr)
      {
        curr_direct.setZero();
        return 2;
      }
      vx = pl[i_nex].x - pl[i_cur].x;
      vy = pl[i_nex].y - pl[i_cur].y;
      vz = pl[i_nex].z - pl[i_cur].z;
      two_dis = vx * vx + vy * vy + vz * vz;
      if (two_dis >= group_dis) { break; }
      disarr.push_back(types[i_nex].dista);
      i_nex++;
    }

    double leng_wid = 0;
    double v1[3], v2[3];
    for (unsigned int j = i_cur + 1; j < i_nex; j++)
    {
      if ((j >= pl.size()) || (i_cur >= pl.size())) break;
      v1[0] = pl[j].x - pl[i_cur].x;
      v1[1] = pl[j].y - pl[i_cur].y;
      v1[2] = pl[j].z - pl[i_cur].z;

      v2[0] = v1[1] * vz - vy * v1[2];
      v2[1] = v1[2] * vx - v1[0] * vz;
      v2[2] = v1[0] * vy - vx * v1[1];

      double lw = v2[0] * v2[0] + v2[1] * v2[1] + v2[2] * v2[2];
      if (lw > leng_wid) { leng_wid = lw; }
    }

    if ((two_dis * two_dis / leng_wid) < p2l_ratio)
    {
      curr_direct.setZero();
      return 0;
    }

    unsigned int disarrsize = static_cast<unsigned int>(disarr.size());
    for (unsigned int j = 0; j < disarrsize - 1; j++)
    {
      for (unsigned int k = j + 1; k < disarrsize; k++)
      {
        if (disarr[j] < disarr[k])
        {
          leng_wid = disarr[j];
          disarr[j] = disarr[k];
          disarr[k] = leng_wid;
        }
      }
    }

    if (disarr[disarr.size() - 2] < 1e-16)
    {
      curr_direct.setZero();
      return 0;
    }

    if (lidar_type == LidarType::Avia)
    {
      double dismax_mid = disarr[0] / disarr[disarrsize / 2];
      double dismid_min = disarr[disarrsize / 2] / disarr[disarrsize - 2];

      if (dismax_mid >= limit_maxmid || dismid_min >= limit_midmin)
      {
        curr_direct.setZero();
        return 0;
      }
    }
    else
    {
      double dismax_min = disarr[0] / disarr[disarrsize - 2];
      if (dismax_min >= limit_maxmin)
      {
        curr_direct.setZero();
        return 0;
      }
    }

    curr_direct << vx, vy, vz;
    curr_direct.normalize();
    return 1;
  }

  bool edge_jump_judge(const PointCloud &pl, std::vector<orgtype> &types, unsigned int i, Surround nor_dir)
  {
    (void)pl;
    if (nor_dir == 0)
    {
      if (types[i - 1].range < blind_sqr || types[i - 2].range < blind_sqr) { return false; }
    }
    else if (nor_dir == 1)
    {
      if (types[i + 1].range < blind_sqr || types[i + 2].range < blind_sqr) { return false; }
    }
    double d1 = types[i + nor_dir - 1].dista;
    double d2 = types[i + 3 * nor_dir - 2].dista;
    double d;

    if (d1 < d2)
    {
      d = d1;
      d1 = d2;
      d2 = d;
    }

    d1 = std::sqrt(d1);
    d2 = std::sqrt(d2);

    if (d1 > edgea * d2 || (d1 - d2) > edgeb) { return false; }

    return true;
  }
};

Preprocess::Preprocess(const PreprocessConfig &config) : impl_(std::make_unique<Impl>(config)) {}

Preprocess::~Preprocess() = default;

LidarScan Preprocess::process(const LivoxScan &scan)
{
  impl_->avia_handler(scan);
  return LidarScan{scan.header_time, PointCloudPtr(new PointCloud(impl_->pl_surf))};
}

LidarScan Preprocess::process(Time header_time, const pcl::PointCloud<ouster_ros::Point> &cloud)
{
  impl_->oust64_handler(cloud);
  return LidarScan{header_time, PointCloudPtr(new PointCloud(impl_->pl_surf))};
}

LidarScan Preprocess::process(Time header_time, const pcl::PointCloud<velodyne_ros::Point> &cloud)
{
  impl_->velodyne_handler(cloud);
  return LidarScan{header_time, PointCloudPtr(new PointCloud(impl_->pl_surf))};
}

LidarScan Preprocess::process(Time header_time, const pcl::PointCloud<xt32_ros::Point> &cloud)
{
  impl_->xt32_handler(cloud);
  return LidarScan{header_time, PointCloudPtr(new PointCloud(impl_->pl_surf))};
}

LidarScan Preprocess::process(Time header_time, const pcl::PointCloud<Pandar128_ros::Point> &cloud)
{
  impl_->Pandar128_handler(cloud);
  return LidarScan{header_time, PointCloudPtr(new PointCloud(impl_->pl_surf))};
}

LidarScan Preprocess::process(Time header_time, const pcl::PointCloud<robosense_ros::Point> &cloud)
{
  impl_->robosense_handler(cloud);
  return LidarScan{header_time, PointCloudPtr(new PointCloud(impl_->pl_surf))};
}

LidarScan Preprocess::process(Time header_time, const pcl::PointCloud<pcl::PointXYZRGB> &cloud)
{
  impl_->l515_handler(cloud);
  return LidarScan{header_time, PointCloudPtr(new PointCloud(impl_->pl_surf))};
}

const PreprocessConfig &Preprocess::config() const { return impl_->config; }

} // namespace fast_livo
