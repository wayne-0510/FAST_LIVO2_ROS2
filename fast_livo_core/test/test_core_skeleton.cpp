// SPDX-License-Identifier: GPL-2.0-only
#include "fast_livo/core/config.h"
#include "fast_livo/core/estimator.h"
#include "fast_livo/core/preprocess.h"

#include <Eigen/Core>
#include <cstdint>
#include <cstring>
#include <gtest/gtest.h>
#include <stdexcept>

namespace fast_livo
{
namespace
{

uint64_t doubleBits(double v)
{
  uint64_t bits = 0;
  std::memcpy(&bits, &v, sizeof(bits));
  return bits;
}

TEST(TypesTest, StampToSecMatchesRos1ToSecBitwise)
{
  struct Case
  {
    int32_t sec;
    uint32_t nsec;
  };
  const Case cases[] = {
      {0, 0},
      {0, 1},
      {0, 999999999},
      {1, 0},
      {1, 500000000},
      {1, 999999999},
      {946685437, 0},
      {946685437, 900000000},
      {946685437, 999700000},
      {1600000000, 0},
      {1600000000, 123456789},
      {1600000000, 999999999},
      {1609459200, 123456789},
      {1612345678, 500000001},
  };

  for (const auto &c : cases)
  {
    const double actual = stampToSec(c.sec, c.nsec);
    const double expected = static_cast<double>(c.sec) + 1e-9 * static_cast<double>(c.nsec);
    EXPECT_EQ(doubleBits(actual), doubleBits(expected))
        << "sec=" << c.sec << " nsec=" << c.nsec;
  }

  // Sanity check that stampToSec preserves the ROS 1 formula even where ns / 1e9 differs by 1 ulp.
  bool found_1ulp_diff = false;
  for (uint32_t nsec = 100000000u; nsec < 100001000u; ++nsec)
  {
    constexpr int32_t kSec = 1600000000;
    const int64_t total_ns = static_cast<int64_t>(kSec) * 1000000000LL + static_cast<int64_t>(nsec);
    const double ros1 = stampToSec(kSec, nsec);
    const double ros2_div = static_cast<double>(total_ns) / 1e9;
    if (doubleBits(ros1) != doubleBits(ros2_div))
    {
      found_1ulp_diff = true;
      EXPECT_EQ(doubleBits(ros1),
                doubleBits(static_cast<double>(kSec) + 1e-9 * static_cast<double>(nsec)));
      break;
    }
  }
  EXPECT_TRUE(found_1ulp_diff);
}

TEST(ConfigTest, SlamModeDerivation)
{
  Config cfg;
  EXPECT_EQ(cfg.slamMode(), SlamMode::Livo);

  cfg.common.img_en = 0;
  cfg.imu.imu_en = true;
  EXPECT_EQ(cfg.slamMode(), SlamMode::OnlyLio);

  cfg.imu.imu_en = false;
  EXPECT_EQ(cfg.slamMode(), SlamMode::OnlyLo);

  cfg.common.lidar_en = 0;
  cfg.common.img_en = 1;
  cfg.imu.imu_en = true;
  EXPECT_EQ(cfg.slamMode(), SlamMode::OnlyLio);
}

TEST(ConfigTest, KeyDefaults)
{
  Config cfg;
  EXPECT_EQ(cfg.vio.grid_n_height, 17);
  EXPECT_EQ(cfg.local_map.half_map_size, 100);
  EXPECT_DOUBLE_EQ(cfg.lio.sigma_num, 3.0);
  EXPECT_DOUBLE_EQ(cfg.time_offset.exposure_time_init, 0.0);
  EXPECT_FALSE(cfg.preprocess.feature_extract_enabled);
  EXPECT_FALSE(cfg.uav.imu_rate_odom);
  EXPECT_FALSE(cfg.uav.gravity_align_en);
  EXPECT_FALSE(cfg.debug.write_debug_files);
}

TEST(PreprocessTest, AviaAndOust64Behavior)
{
  PreprocessConfig pcfg;
  pcfg.lidar_type = LidarType::Avia;
  pcfg.scan_line = 4;
  pcfg.blind = 1.0; // blind_sqr = 1.0
  pcfg.point_filter_num = 2;
  pcfg.feature_extract_enabled = false;
  Preprocess pp(pcfg);
  EXPECT_EQ(pp.config().scan_line, pcfg.scan_line);

  LivoxScan livox;
  livox.header_time = 123.456;
  // valid_num=1 (skipped by %2), line=0
  livox.points.push_back(LivoxPoint{1000000u, 2.0f, 0.0f, 0.0f, 10, 0, 0});
  // valid_num=2 (kept), r^2=4 >= 1, curvature=2.0 -> jump>1.0 -> 1.0 + 0.004166667f
  livox.points.push_back(LivoxPoint{2000000u, 2.0f, 0.0f, 0.0f, 20, 0, 0});
  // line=5 >= N_SCANS (ignored)
  livox.points.push_back(LivoxPoint{2100000u, 3.0f, 0.0f, 0.0f, 30, 0, 5});
  // valid_num=3 (skipped by %2), line=1
  livox.points.push_back(LivoxPoint{2200000u, 3.0f, 0.0f, 0.0f, 40, 0, 1});
  // valid_num=4 (kept), r^2=0.25 < 1 (blind filtered)
  livox.points.push_back(LivoxPoint{2300000u, 0.5f, 0.0f, 0.0f, 50, 0, 1});
  // valid_num=5 (skipped), line=2
  livox.points.push_back(LivoxPoint{2400000u, 3.0f, 0.0f, 0.0f, 60, 0, 2});
  // valid_num=6 (kept), r^2=9 >= 1, curvature=0.5 (within 1.0 of 1.004166667)
  livox.points.push_back(LivoxPoint{500000u, 3.0f, 0.0f, 0.0f, 70, 0, 2});

  const LidarScan out_livox = pp.process(livox);
  EXPECT_DOUBLE_EQ(out_livox.header_time, 123.456);
  ASSERT_NE(out_livox.points, nullptr);
  ASSERT_EQ(out_livox.points->size(), 2u);
  EXPECT_FLOAT_EQ(out_livox.points->points[0].x, 2.0f);
  EXPECT_FLOAT_EQ(out_livox.points->points[0].intensity, 20.0f);
  EXPECT_FLOAT_EQ(out_livox.points->points[0].curvature, 0.0f + 0.004166667f);
  EXPECT_FLOAT_EQ(out_livox.points->points[1].x, 3.0f);
  EXPECT_FLOAT_EQ(out_livox.points->points[1].intensity, 70.0f);
  EXPECT_FLOAT_EQ(out_livox.points->points[1].curvature, 0.5f);

  PreprocessConfig ocfg;
  ocfg.lidar_type = LidarType::Oust64;
  ocfg.scan_line = 64;
  ocfg.blind = 1.0;
  ocfg.point_filter_num = 2;
  ocfg.feature_extract_enabled = false;
  Preprocess opp(ocfg);

  pcl::PointCloud<ouster_ros::Point> ouster;
  auto makeOustPt = [](float x, uint32_t t, float intensity) {
    ouster_ros::Point p{};
    p.x = x;
    p.t = t;
    p.intensity = intensity;
    return p;
  };
  ouster.push_back(makeOustPt(5.0f, 3000000u, 11.0f)); // i=0 kept, t=3.0
  ouster.push_back(makeOustPt(5.0f, 2000000u, 12.0f)); // i=1 filtered
  ouster.push_back(makeOustPt(0.5f, 1000000u, 13.0f)); // i=2 blind filtered
  ouster.push_back(makeOustPt(5.0f, 1500000u, 14.0f)); // i=3 filtered
  ouster.push_back(makeOustPt(4.0f, 1000000u, 15.0f)); // i=4 kept, t=1.0

  const LidarScan out_ouster = opp.process(789.012, ouster);
  EXPECT_DOUBLE_EQ(out_ouster.header_time, 789.012);
  ASSERT_NE(out_ouster.points, nullptr);
  ASSERT_EQ(out_ouster.points->size(), 2u);
  // Sorted ascending by curvature (t / 1e6).
  EXPECT_FLOAT_EQ(out_ouster.points->points[0].curvature, 1.0f);
  EXPECT_FLOAT_EQ(out_ouster.points->points[0].x, 4.0f);
  EXPECT_FLOAT_EQ(out_ouster.points->points[0].intensity, 15.0f);
  EXPECT_FLOAT_EQ(out_ouster.points->points[1].curvature, 3.0f);
  EXPECT_FLOAT_EQ(out_ouster.points->points[1].x, 5.0f);
  EXPECT_FLOAT_EQ(out_ouster.points->points[1].intensity, 11.0f);
}

TEST(EstimatorSkeletonTest, StubBehavior)
{
  Config cfg;
  cfg.camera.width = 640;
  cfg.camera.height = 512;
  cfg.camera.fx = 500.0;
  cfg.camera.fy = 500.0;
  cfg.camera.cx = 320.0;
  cfg.camera.cy = 256.0;
  Estimator est(cfg);
  EXPECT_EQ(Eigen::nbThreads(), 1);
  EXPECT_EQ(Eigen::l1CacheSize(), 32 * 1024);
  EXPECT_EQ(Eigen::l2CacheSize(), 256 * 1024);
  EXPECT_EQ(Eigen::l3CacheSize(), 2 * 1024 * 1024);
  EXPECT_EQ(est.config().vio.grid_n_height, 17);
  EXPECT_FALSE(est.step().has_value());
  EXPECT_FALSE(est.propagatedState().has_value());
  EXPECT_FALSE(est.saveMap("/tmp/unused"));
}

TEST(EstimatorSkeletonTest, CameraInitializationRules)
{
  Config only_lio;
  only_lio.common.img_en = 0;
  EXPECT_EQ(only_lio.slamMode(), SlamMode::OnlyLio);
  EXPECT_NO_THROW({ Estimator est(only_lio); });

  Config bad_livo;
  bad_livo.common.img_en = 1;
  bad_livo.common.lidar_en = 1;
  bad_livo.camera.width = 0;
  EXPECT_EQ(bad_livo.slamMode(), SlamMode::Livo);
  EXPECT_THROW({ Estimator est(bad_livo); }, std::invalid_argument);
}

} // namespace
} // namespace fast_livo
