// SPDX-License-Identifier: GPL-2.0-only
#include "test_eigen_abi_adapter.h"

#include <Eigen/Core>
#include <gtest/gtest.h>
#include <pcl/filters/voxel_grid.h>

namespace fast_livo
{
namespace
{

constexpr std::size_t kInitialCount = 64;
constexpr std::size_t kAppendCount = 1024;

Point makeCorePoint(std::size_t idx)
{
  Point p;
  p.x = static_cast<float>(idx) * 0.25f;
  p.y = static_cast<float>(idx) * -0.5f;
  p.z = static_cast<float>(idx) * 0.125f;
  p.intensity = static_cast<float>(idx);
  return p;
}

pcl::PointXYZRGB makeCoreRgbPoint(std::size_t idx)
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

TEST(EigenAbiTest, StaticAlignmentCheck)
{
  static_assert(EIGEN_DEFAULT_ALIGN_BYTES == 16,
                "fast_livo_core must use 16-byte Eigen default alignment to match distro libpcl and adapters");
  EXPECT_EQ(EIGEN_DEFAULT_ALIGN_BYTES, 16);
#if !defined(__SANITIZE_ADDRESS__)
  static_assert(EIGEN_MALLOC_ALREADY_ALIGNED == 1,
                "fast_livo_core must use plain std::malloc/std::free to match distro libpcl");
  EXPECT_EQ(EIGEN_MALLOC_ALREADY_ALIGNED, 1);
#endif
}

TEST(EigenAbiTest, AdapterAllocCoreRealloc)
{
  PointCloudPtr cloud = test_abi::adapterMakeCloud(kInitialCount);
  PointCloudRgbPtr rgb = test_abi::adapterMakeRgbCloud(kInitialCount);
  ASSERT_EQ(cloud->size(), kInitialCount);
  ASSERT_EQ(rgb->size(), kInitialCount);

  for (std::size_t i = 0; i < kAppendCount; ++i)
  {
    cloud->push_back(makeCorePoint(kInitialCount + i));
    rgb->push_back(makeCoreRgbPoint(kInitialCount + i));
  }

  ASSERT_EQ(cloud->size(), kInitialCount + kAppendCount);
  ASSERT_EQ(rgb->size(), kInitialCount + kAppendCount);
  EXPECT_FLOAT_EQ(cloud->points[0].x, 0.0f);
  EXPECT_FLOAT_EQ(cloud->points[kInitialCount + kAppendCount - 1].intensity,
                  static_cast<float>(kInitialCount + kAppendCount - 1));
  EXPECT_EQ(rgb->points[0].r, 0u);
  EXPECT_EQ(rgb->points[kInitialCount + kAppendCount - 1].b,
            static_cast<std::uint8_t>(((kInitialCount + kAppendCount - 1) * 7) & 0xFF));
}

TEST(EigenAbiTest, CoreAllocAdapterRealloc)
{
  PointCloudPtr cloud(new PointCloud());
  PointCloudRgbPtr rgb(new PointCloudRgb());
  for (std::size_t i = 0; i < kInitialCount; ++i)
  {
    cloud->push_back(makeCorePoint(i));
    rgb->push_back(makeCoreRgbPoint(i));
  }

  test_abi::adapterAppendCloud(cloud, kAppendCount);
  test_abi::adapterAppendRgbCloud(rgb, kAppendCount);

  ASSERT_EQ(cloud->size(), kInitialCount + kAppendCount);
  ASSERT_EQ(rgb->size(), kInitialCount + kAppendCount);
  EXPECT_FLOAT_EQ(cloud->points[10].x, 2.5f);
  EXPECT_FLOAT_EQ(cloud->points[kInitialCount + kAppendCount - 1].intensity,
                  static_cast<float>(kInitialCount + kAppendCount - 1));
  EXPECT_EQ(rgb->points[10].g, static_cast<std::uint8_t>(30u));
  EXPECT_EQ(rgb->points[kInitialCount + kAppendCount - 1].r,
            static_cast<std::uint8_t>((kInitialCount + kAppendCount - 1) & 0xFF));
}

TEST(EigenAbiTest, SystemPclVoxelGridCoreRealloc)
{
  PointCloudPtr input(new PointCloud());
  input->reserve(2000);
  for (std::size_t i = 0; i < 2000; ++i)
  {
    Point p;
    p.x = static_cast<float>(i % 20) * 0.25f;
    p.y = static_cast<float>((i / 20) % 20) * 0.25f;
    p.z = static_cast<float>(i / 400) * 0.25f;
    p.intensity = static_cast<float>(i);
    input->push_back(p);
  }

  PointCloudPtr filtered(new PointCloud());
  pcl::VoxelGrid<Point> vg;
  vg.setLeafSize(0.1f, 0.1f, 0.1f);
  vg.setInputCloud(input);
  vg.filter(*filtered);

  const std::size_t initial_filtered = filtered->size();
  ASSERT_GT(initial_filtered, 0u);

  for (std::size_t i = 0; i < kAppendCount; ++i)
  {
    filtered->push_back(makeCorePoint(i));
  }

  ASSERT_EQ(filtered->size(), initial_filtered + kAppendCount);
  EXPECT_FLOAT_EQ(filtered->points[initial_filtered].intensity, 0.0f);
  EXPECT_FLOAT_EQ(filtered->points[initial_filtered + kAppendCount - 1].intensity,
                  static_cast<float>(kAppendCount - 1));
}

} // namespace
} // namespace fast_livo
