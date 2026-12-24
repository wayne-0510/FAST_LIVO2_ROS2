// SPDX-License-Identifier: GPL-2.0-only
#include "test_eigen_abi_adapter.h"

namespace fast_livo::test_abi
{

namespace
{
Point makePoint(std::size_t idx)
{
  Point p;
  p.x = static_cast<float>(idx) * 0.25f;
  p.y = static_cast<float>(idx) * -0.5f;
  p.z = static_cast<float>(idx) * 0.125f;
  p.intensity = static_cast<float>(idx);
  return p;
}

pcl::PointXYZRGB makeRgbPoint(std::size_t idx)
{
  pcl::PointXYZRGB p;
  p.x = static_cast<float>(idx) * 0.25f;
  p.y = static_cast<float>(idx) * -0.5f;
  p.z = static_cast<float>(idx) * 0.125f;
  p.r = static_cast<std::uint8_t>(idx & 0xFF);
  p.g = static_cast<std::uint8_t>((idx * 3) & 0xFF);
  p.b = static_cast<std::uint8_t>((idx * 7) & 0xFF);
  return p;
}
} // namespace

PointCloudPtr adapterMakeCloud(std::size_t n)
{
  PointCloudPtr cloud(new PointCloud());
  for (std::size_t i = 0; i < n; ++i)
  {
    cloud->push_back(makePoint(i));
  }
  return cloud;
}

PointCloudRgbPtr adapterMakeRgbCloud(std::size_t n)
{
  PointCloudRgbPtr cloud(new PointCloudRgb());
  for (std::size_t i = 0; i < n; ++i)
  {
    cloud->push_back(makeRgbPoint(i));
  }
  return cloud;
}

void adapterAppendCloud(PointCloudPtr &cloud, std::size_t extra)
{
  const std::size_t base = cloud->size();
  for (std::size_t i = 0; i < extra; ++i)
  {
    cloud->push_back(makePoint(base + i));
  }
}

void adapterAppendRgbCloud(PointCloudRgbPtr &cloud, std::size_t extra)
{
  const std::size_t base = cloud->size();
  for (std::size_t i = 0; i < extra; ++i)
  {
    cloud->push_back(makeRgbPoint(base + i));
  }
}

} // namespace fast_livo::test_abi
