// SPDX-License-Identifier: GPL-2.0-only
#include "camera_factory.h"

#include <stdexcept>
#include <string>

namespace fast_livo
{

namespace
{
double distortionAt(const std::vector<double> &d, std::size_t idx)
{
  return idx < d.size() ? d[idx] : 0.0;
}
} // namespace

std::unique_ptr<CameraModel> makeCamera(const CameraConfig &cfg)
{
  if (cfg.width <= 0 || cfg.height <= 0 || cfg.scale <= 0.0)
  {
    throw std::invalid_argument("Invalid camera dimensions/scale: width=" + std::to_string(cfg.width) +
                                " height=" + std::to_string(cfg.height) + " scale=" + std::to_string(cfg.scale));
  }

  const double d0 = distortionAt(cfg.distortion, 0);
  const double d1 = distortionAt(cfg.distortion, 1);
  const double d2 = distortionAt(cfg.distortion, 2);
  const double d3 = distortionAt(cfg.distortion, 3);

  if (cfg.model == "Pinhole")
  {
    return std::make_unique<PinholeCamera>(
        cfg.width, cfg.height, cfg.scale, cfg.fx, cfg.fy, cfg.cx, cfg.cy, d0, d1, d2, d3);
  }
  if (cfg.model == "EquidistantCamera")
  {
    return std::make_unique<EquidistantCamera>(
        cfg.width, cfg.height, cfg.scale, cfg.fx, cfg.fy, cfg.cx, cfg.cy, d0, d1, d2, d3);
  }

  throw std::invalid_argument("Unsupported camera model: " + cfg.model);
}

} // namespace fast_livo
