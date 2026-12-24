// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "fast_livo/core/types.h"

#include <Eigen/Geometry>

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <string>

namespace fast_livo_ros2
{

class TrajectoryWriter
{
public:
  TrajectoryWriter() = default;

  bool open(const std::string &exact_path,
            const std::string &tum9_path,
            const std::string &timings_path)
  {
    close();
    poses_ = 0;
    if (!exact_path.empty())
    {
      ensureParent(exact_path);
      exact_.open(exact_path, std::ios::out | std::ios::trunc);
      if (!exact_.is_open()) return false;
      exact_ << std::defaultfloat << std::setprecision(17);
    }
    if (!tum9_path.empty())
    {
      ensureParent(tum9_path);
      tum9_.open(tum9_path, std::ios::out | std::ios::trunc);
      if (!tum9_.is_open()) return false;
      tum9_ << std::fixed << std::setprecision(9);
    }
    if (!timings_path.empty())
    {
      ensureParent(timings_path);
      timings_.open(timings_path, std::ios::out | std::ios::trunc);
      if (!timings_.is_open()) return false;
      timings_ << "stage,t,total_ms,lio_ms,vio_ms,map_update_ms\n";
      timings_ << std::fixed << std::setprecision(6);
    }
    return true;
  }

  void writeStep(const fast_livo::StepResult &res)
  {
    if (res.stage == fast_livo::Stage::Wait)
    {
      return;
    }

    if (timings_.is_open())
    {
      timings_ << stageName(res.stage) << ','
               << std::fixed << std::setprecision(9) << res.state.t << ','
               << std::fixed << std::setprecision(6)
               << res.timings.total_ms << ','
               << res.timings.lio_ms << ','
               << res.timings.vio_ms << ','
               << res.timings.map_update_ms << '\n';
    }

    // Write poses ONLY on Lio and Lo stages.
    if (res.stage == fast_livo::Stage::Lio || res.stage == fast_livo::Stage::Lo)
    {
      const Eigen::Quaterniond q(res.state.R);
      if (exact_.is_open())
      {
        exact_ << res.state.t << ' '
               << res.state.p.x() << ' ' << res.state.p.y() << ' ' << res.state.p.z() << ' '
               << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
      }
      if (tum9_.is_open())
      {
        tum9_ << res.state.t << ' '
              << res.state.p.x() << ' ' << res.state.p.y() << ' ' << res.state.p.z() << ' '
              << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
      }
      ++poses_;
    }
  }

  void flush()
  {
    if (exact_.is_open()) exact_.flush();
    if (tum9_.is_open()) tum9_.flush();
    if (timings_.is_open()) timings_.flush();
  }

  void close()
  {
    if (exact_.is_open()) exact_.close();
    if (tum9_.is_open()) tum9_.close();
    if (timings_.is_open()) timings_.close();
  }

  size_t poseCount() const noexcept { return poses_; }

private:
  static const char *stageName(fast_livo::Stage s) noexcept
  {
    switch (s)
    {
    case fast_livo::Stage::Lio:
      return "lio";
    case fast_livo::Stage::Vio:
      return "vio";
    case fast_livo::Stage::Lo:
      return "lo";
    default:
      return "wait";
    }
  }

  static void ensureParent(const std::string &path)
  {
    const auto parent = std::filesystem::path(path).parent_path();
    if (!parent.empty())
    {
      std::filesystem::create_directories(parent);
    }
  }

  std::ofstream exact_;
  std::ofstream tum9_;
  std::ofstream timings_;
  size_t poses_ = 0;
};

} // namespace fast_livo_ros2
