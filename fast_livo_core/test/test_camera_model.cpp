// SPDX-License-Identifier: GPL-2.0-only
#include "camera_model.h"
#include "image_sampling.h"

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <gtest/gtest.h>
#include <iostream>
#include <limits>
#include <opencv2/calib3d.hpp>
#include <random>
#include <string>

#ifndef FAST_LIVO_TEST_DATA_DIR
#error "FAST_LIVO_TEST_DATA_DIR must be defined"
#endif

namespace fast_livo
{
namespace
{

cv::Mat randomImage(int cols, int rows)
{
  cv::Mat img(rows, cols, CV_8UC1);
  std::mt19937 g(7);
  for (int r = 0; r < rows; ++r)
  {
    for (int c = 0; c < cols; ++c)
    {
      img.at<uchar>(r, c) = static_cast<uchar>(g() >> 24);
    }
  }
  return img;
}

cv::Mat patternImage(int cols, int rows)
{
  cv::Mat img(rows, cols, CV_8UC1);
  for (int r = 0; r < rows; ++r)
  {
    for (int c = 0; c < cols; ++c)
    {
      img.at<uchar>(r, c) = static_cast<uchar>((3 * c + 2 * r + ((c / 7 + r / 5) % 2) * 40) % 256);
    }
  }
  return img;
}

TEST(ImageSampling, VisionGolden)
{
  const cv::Mat img[2] = {randomImage(64, 48), patternImage(64, 48)};
  std::ifstream in(std::string(FAST_LIVO_TEST_DATA_DIR) + "/vision_golden.txt");
  ASSERT_TRUE(in.is_open());

  std::string type, us, vs, refs;
  int k = 0, count = 0;
  float max_i = 0.0f, max_s = 0.0f;
  // The data comes from x86_64 without FMA; other targets round differently. Allow a few float steps at
  // the largest intermediate value: 255 for interpolation, the gradient matrix trace (255^2) for the score.
  constexpr float kEps = std::numeric_limits<float>::epsilon();
  constexpr float tol_i = 8.0f * kEps * 255.0f;
  constexpr float tol_s = 8.0f * kEps * 255.0f * 255.0f;
  while (in >> type >> k >> us >> vs >> refs)
  {
    const float u = std::strtof(us.c_str(), nullptr);
    const float v = std::strtof(vs.c_str(), nullptr);
    const float ref = std::strtof(refs.c_str(), nullptr);
    const bool is_i = type == "I";
    const float out = is_i ? interpolateBilinear(img[k], u, v)
                           : shiTomasiScore(img[k], static_cast<int>(u), static_cast<int>(v));
    float &max_diff = is_i ? max_i : max_s;
    max_diff = std::max(max_diff, std::abs(out - ref));
    EXPECT_NEAR(out, ref, is_i ? tol_i : tol_s) << type << ' ' << k << ' ' << u << ' ' << v;
    ++count;
  }
  EXPECT_EQ(count, 3112);
  std::cout << "[vision_golden] n=" << count << " max|dI|=" << max_i << " max|dS|=" << max_s << '\n';
}

TEST(ImageSampling, SubMatrixEqualsClone)
{
  const cv::Mat big = randomImage(64, 48);
  const cv::Mat sub = big(cv::Rect(5, 7, 30, 25));
  const cv::Mat copy = sub.clone();
  ASSERT_NE(sub.step, copy.step);
  for (int v = 0; v < sub.rows - 1; ++v)
  {
    for (int u = 0; u < sub.cols - 1; ++u)
    {
      EXPECT_EQ(interpolateBilinear(sub, u + 0.3f, v + 0.7f),
                interpolateBilinear(copy, u + 0.3f, v + 0.7f));
      EXPECT_EQ(shiTomasiScore(sub, u, v), shiTomasiScore(copy, u, v));
    }
  }
}

TEST(ImageSampling, ShiTomasiBorders)
{
  const cv::Mat img = randomImage(20, 18);
  EXPECT_GT(shiTomasiScore(img, 5, 5), 0.0f);
  EXPECT_GT(shiTomasiScore(img, 14, 12), 0.0f);
  EXPECT_EQ(shiTomasiScore(img, 4, 5), 0.0f);
  EXPECT_EQ(shiTomasiScore(img, 15, 5), 0.0f);
  EXPECT_EQ(shiTomasiScore(img, 5, 4), 0.0f);
  EXPECT_EQ(shiTomasiScore(img, 5, 13), 0.0f);
}

PinholeCamera pinhole(double k1 = 0.0, double k2 = 0.0, double p1 = 0.0, double p2 = 0.0)
{
  return PinholeCamera(640, 480, 1.0, 400.0, 410.0, 320.5, 240.25, k1, k2, p1, p2);
}

EquidistantCamera fisheye(double k1 = 0.0, double k2 = 0.0, double k3 = 0.0, double k4 = 0.0)
{
  return EquidistantCamera(640, 480, 1.0, 400.0, 410.0, 320.5, 240.25, k1, k2, k3, k4);
}

TEST(CameraModel, FisheyeOnAxis)
{
  for (const auto &cam : {fisheye(), fisheye(-0.04, -0.01, 0.01, -0.004)})
  {
    const Eigen::Vector2d px = cam.world2cam(Eigen::Vector3d(0.0, 0.0, 3.0));
    EXPECT_EQ(px.x(), 320.5);
    EXPECT_EQ(px.y(), 240.25);
    const Eigen::Vector3d b = cam.cam2world(px);
    EXPECT_EQ(b, Eigen::Vector3d(0.0, 0.0, 1.0));
  }
}

TEST(CameraModel, ZeroFisheyeIsPinhole)
{
  const Eigen::Vector3d p(0.7, -0.4, 1.5);
  EXPECT_EQ(fisheye().world2cam(p), pinhole().world2cam(p));
  EXPECT_EQ(fisheye().cam2world(100.0, 50.0), pinhole().cam2world(100.0, 50.0));
}

TEST(CameraModel, EachCoefficientHasAnEffect)
{
  const Eigen::Vector3d p(0.5, -0.3, 1.0);
  for (int i = 0; i < 4; ++i)
  {
    double k[4] = {0.0, 0.0, 0.0, 0.0};
    k[i] = 0.05;
    const PinholeCamera pin = pinhole(k[0], k[1], k[2], k[3]);
    EXPECT_GT((pin.world2cam(p) - pinhole().world2cam(p)).norm(), 1e-3) << "pinhole " << i;
    EXPECT_GT((pin.cam2world(500.0, 100.0) - pinhole().cam2world(500.0, 100.0)).norm(), 1e-6)
        << "pinhole " << i;
    const EquidistantCamera fish = fisheye(k[0], k[1], k[2], k[3]);
    EXPECT_GT((fish.world2cam(p) - fisheye().world2cam(p)).norm(), 1e-3) << "fisheye " << i;
    EXPECT_GT((fish.cam2world(500.0, 100.0) - fisheye().cam2world(500.0, 100.0)).norm(), 1e-6)
        << "fisheye " << i;
  }
}

TEST(CameraModel, IsInFrameBorders)
{
  const PinholeCamera cam = pinhole();
  for (int b : {0, 8})
  {
    EXPECT_TRUE(cam.isInFrame({b, b}, b));
    EXPECT_TRUE(cam.isInFrame({639 - b, 479 - b}, b));
    EXPECT_FALSE(cam.isInFrame({b - 1, b}, b));
    EXPECT_FALSE(cam.isInFrame({b, b - 1}, b));
    EXPECT_FALSE(cam.isInFrame({640 - b, b}, b));
    EXPECT_FALSE(cam.isInFrame({b, 480 - b}, b));
  }
}

TEST(CameraModel, ScaledSizeTruncates)
{
  const PinholeCamera cam(641, 479, 0.5, 400.0, 410.0, 320.0, 240.0);
  EXPECT_EQ(cam.width(), 320);
  EXPECT_EQ(cam.height(), 239);
  EXPECT_EQ(cam.fx(), 200.0);
  EXPECT_EQ(cam.fy(), 205.0);
  EXPECT_EQ(cam.cx(), 160.0);
  EXPECT_EQ(cam.cy(), 120.0);
}

TEST(CameraModel, UndistortImage)
{
  const cv::Mat raw = patternImage(640, 480);
  cv::Mat out;
  pinhole().undistortImage(raw, out);
  EXPECT_NE(out.data, raw.data);
  EXPECT_EQ(cv::norm(out, raw, cv::NORM_INF), 0.0);

  pinhole(-0.28, 0.07, 8e-4, -2e-4).undistortImage(raw, out);
  const cv::Matx33d k(400.0, 0.0, 320.5, 0.0, 410.0, 240.25, 0.0, 0.0, 1.0);
  cv::Mat expected;
  cv::undistort(raw, expected, k, cv::Vec4d(-0.28, 0.07, 8e-4, -2e-4));
  EXPECT_LE(cv::norm(out, expected, cv::NORM_INF), 1.0);
  EXPECT_GT(cv::norm(out, raw, cv::NORM_INF), 1.0);
}

} // namespace
} // namespace fast_livo
