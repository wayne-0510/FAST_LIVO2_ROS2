// SPDX-License-Identifier: GPL-2.0-only
// fast_livo_core: logging seam so the core never calls ROS_INFO / RCLCPP_INFO.
#pragma once

#include <memory>
#include <string>

namespace fast_livo
{

enum class LogLevel
{
  Debug,
  Info,
  Warn,
  Error
};

class Logger
{
public:
  virtual ~Logger() = default;
  virtual bool isEnabled(LogLevel /*level*/) const { return true; }
  virtual void log(LogLevel level, const std::string &msg) = 0;
};

// Default: stderr, Info and above. Adapters replace it with an rclcpp / ROS 1 logger.
std::shared_ptr<Logger> makeStderrLogger(LogLevel min_level = LogLevel::Info);

} // namespace fast_livo
