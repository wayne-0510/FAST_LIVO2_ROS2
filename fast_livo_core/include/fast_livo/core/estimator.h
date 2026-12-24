// SPDX-License-Identifier: GPL-2.0-only
// fast_livo_core: the ROS-agnostic FAST-LIVO2 estimator.
//
// Threading contract: an Estimator is NOT thread-safe. One thread owns it, feeds inputs in
// arrival order and calls step() until it returns no result. Buffering across threads is the
// adapter's job. This keeps the core deterministic: same input sequence and
// any num_threads => same output, which the regression check relies on.
#pragma once

#include "fast_livo/core/config.h"
#include "fast_livo/core/logger.h"
#include "fast_livo/core/types.h"

#include <memory>
#include <optional>

namespace fast_livo
{

class Estimator
{
public:
  explicit Estimator(const Config &config, std::shared_ptr<Logger> logger = makeStderrLogger());
  ~Estimator();
  Estimator(const Estimator &) = delete;
  Estimator &operator=(const Estimator &) = delete;

  // ---- inputs (upstream: imu_cbk / livox_pcl_cbk / standard_pcl_cbk / img_cbk minus ROS) ----
  // Pass raw sensor header timestamps; configured time offsets are applied inside the core.
  void addImu(const ImuSample &imu);
  void addLidar(const LidarScan &scan); // already preprocessed, see fast_livo/core/preprocess.h
  void addImage(const Image &image);

  // ---- processing (upstream: one iteration of LIVMapper::run) ----
  // Runs sync_packages + IMU processing + LIO or VIO update for at most one package.
  // Returns std::nullopt when not enough data is buffered.
  std::optional<StepResult> step(const OutputRequest &request = {});

  // ---- high-rate output (upstream: imu_prop_callback) ----
  // Pure read-only getter for the latest EKF state propagated eagerly by addImu() / step().
  std::optional<NavState> propagatedState() const;

  // ---- map access / export (upstream: savePCD, colmap output) ----
  const Config &config() const;
  // NOT thread-safe: adapter must invoke on the Estimator-owning thread (e.g., worker FIFO SaveMapCmd).
  bool saveMap(const std::string &directory) const;

  // ---- extension seam: extra measurement updates ----
  // void addRange(const RangeMeasurement &uwb);   // planned, not part of the port

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace fast_livo
