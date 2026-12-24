// SPDX-License-Identifier: GPL-2.0-only
#include "camera_factory.h"

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <gtest/gtest.h>
#include <iostream>
#include <stdexcept>
#include <string>

#ifndef FAST_LIVO_TEST_DATA_DIR
#error "FAST_LIVO_TEST_DATA_DIR must be defined"
#endif

namespace fast_livo
{
namespace
{

CameraConfig pinholeConfig()
{
  CameraConfig c;
  c.model = "Pinhole";
  c.width = 1280;
  c.height = 1024;
  c.scale = 0.5;
  c.fx = 1293.56944;
  c.fy = 1293.3155;
  c.cx = 626.91359;
  c.cy = 522.799224;
  c.distortion = {-0.076160, 0.123001, -0.00113, 0.000251};
  return c;
}

CameraConfig ntuViralConfig()
{
  CameraConfig c;
  c.model = "Pinhole";
  c.width = 752;
  c.height = 480;
  c.scale = 1.0;
  c.fx = 425.0258563372763;
  c.fy = 426.7976260903337;
  c.cx = 386.0151866550880;
  c.cy = 241.9130336743440;
  c.distortion = {-0.288105327549552, 0.074578284234601, 7.784489598138802e-04, -2.277853975035461e-04};
  return c;
}

CameraConfig marsLvigConfig()
{
  CameraConfig c;
  c.model = "Pinhole";
  c.width = 2448;
  c.height = 2048;
  c.scale = 0.25;
  c.fx = 1444.431662789634;
  c.fy = 1444.343536688358;
  c.cx = 1177.801079401826;
  c.cy = 1043.601026568268;
  c.distortion = {-0.05729528706141188, 0.1210407244166642, 0.001274128378760289, 0.0004389741530109464};
  return c;
}

CameraConfig hilti22Config()
{
  CameraConfig c;
  c.model = "EquidistantCamera";
  c.width = 720;
  c.height = 540;
  c.scale = 1.0;
  c.fx = 351.31400364193297;
  c.fy = 351.4911744656785;
  c.cx = 367.8522793375995;
  c.cy = 253.8402144980996;
  c.distortion = {-0.03696737352869157, -0.008917880497032812, 0.008912969593422046, -0.0037685977496087313};
  return c;
}

void checkAgainstGolden(const std::string &name, const CameraConfig &cfg)
{
  auto cam = makeCamera(cfg);
  const std::string path = std::string(FAST_LIVO_TEST_DATA_DIR) + "/camera_golden_" + name + ".txt";
  std::ifstream in(path);
  ASSERT_TRUE(in.is_open()) << "Failed to open " << path;

  int count = 0;
  double max_du = 0.0, max_dv = 0.0;
  double max_dbx = 0.0, max_dby = 0.0, max_dbz = 0.0;
  double x, y, z, u_ref, v_ref, bx_ref, by_ref, bz_ref;
  while (in >> x >> y >> z >> u_ref >> v_ref >> bx_ref >> by_ref >> bz_ref)
  {
    const Eigen::Vector2d px = cam->world2cam(Eigen::Vector3d(x, y, z));
    const Eigen::Vector3d b = cam->cam2world(px(0), px(1));
    max_du = std::max(max_du, std::abs(px(0) - u_ref));
    max_dv = std::max(max_dv, std::abs(px(1) - v_ref));
    max_dbx = std::max(max_dbx, std::abs(b(0) - bx_ref));
    max_dby = std::max(max_dby, std::abs(b(1) - by_ref));
    max_dbz = std::max(max_dbz, std::abs(b(2) - bz_ref));
    ++count;
  }
  ASSERT_EQ(count, 1000) << name;
  std::cout << "[camera_golden:" << name << "] n=" << count
            << " max|du|=" << max_du << " max|dv|=" << max_dv
            << " max|dbx|=" << max_dbx << " max|dby|=" << max_dby << " max|dbz|=" << max_dbz << '\n';
  EXPECT_LE(max_du, 1e-9) << name;
  EXPECT_LE(max_dv, 1e-9) << name;
  EXPECT_LE(max_dbx, 1e-12) << name;
  EXPECT_LE(max_dby, 1e-12) << name;
  EXPECT_LE(max_dbz, 1e-12) << name;
}

TEST(CameraFactoryTest, GoldenPinhole) { checkAgainstGolden("pinhole", pinholeConfig()); }
TEST(CameraFactoryTest, GoldenNtuViral) { checkAgainstGolden("ntu_viral", ntuViralConfig()); }
TEST(CameraFactoryTest, GoldenMarsLvig) { checkAgainstGolden("mars_lvig", marsLvigConfig()); }
TEST(CameraFactoryTest, GoldenHilti22) { checkAgainstGolden("hilti22", hilti22Config()); }

TEST(CameraFactoryTest, InvalidConfigsThrow)
{
  CameraConfig c = pinholeConfig();
  c.model = "Omni";
  EXPECT_THROW(makeCamera(c), std::invalid_argument);

  c = pinholeConfig();
  c.width = 0;
  EXPECT_THROW(makeCamera(c), std::invalid_argument);

  c = pinholeConfig();
  c.height = -1;
  EXPECT_THROW(makeCamera(c), std::invalid_argument);

  c = pinholeConfig();
  c.scale = 0.0;
  EXPECT_THROW(makeCamera(c), std::invalid_argument);
}

TEST(CameraFactoryTest, PadsShortDistortionVector)
{
  CameraConfig c = pinholeConfig();
  c.distortion = {-0.07};
  EXPECT_NO_THROW(makeCamera(c));

  c = hilti22Config();
  c.distortion.clear();
  EXPECT_NO_THROW(makeCamera(c));
}

} // namespace
} // namespace fast_livo
