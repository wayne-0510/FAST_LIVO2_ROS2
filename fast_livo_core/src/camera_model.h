// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <Eigen/Core>
#include <opencv2/core.hpp>

namespace fast_livo
{

// Immutable after construction, so one instance can be shared between threads.
class CameraModel
{
public:
  // Size and intrinsics are given at full resolution and stored scaled.
  CameraModel(int width, int height, double scale, double fx, double fy, double cx, double cy);
  virtual ~CameraModel() = default;

  int width() const { return width_; }
  int height() const { return height_; }
  double scale() const { return scale_; }
  double fx() const { return fx_; }
  double fy() const { return fy_; }
  double cx() const { return cx_; }
  double cy() const { return cy_; }

  // Unit bearing vector through pixel (u, v).
  virtual Eigen::Vector3d cam2world(double u, double v) const = 0;
  Eigen::Vector3d cam2world(const Eigen::Vector2d &px) const { return cam2world(px.x(), px.y()); }

  // Pixel of a camera-frame point; the caller must reject z <= 0.
  virtual Eigen::Vector2d world2cam(const Eigen::Vector3d &point) const = 0;

  bool isInFrame(const Eigen::Vector2i &px, int border = 0) const;

protected:
  // Linear part shared by all models: normalised image plane <-> pixel.
  Eigen::Vector2d toPixel(double x, double y) const { return {fx_ * x + cx_, fy_ * y + cy_}; }
  Eigen::Vector2d toPlane(double u, double v) const { return {(u - cx_) / fx_, (v - cy_) / fy_}; }

private:
  int width_;
  int height_;
  double scale_;
  double fx_, fy_, cx_, cy_;
};

// Pinhole with radial-tangential (Brown-Conrady) distortion.
class PinholeCamera : public CameraModel
{
public:
  PinholeCamera(int width, int height, double scale, double fx, double fy, double cx, double cy,
                double k1 = 0.0, double k2 = 0.0, double p1 = 0.0, double p2 = 0.0);

  using CameraModel::cam2world;
  Eigen::Vector3d cam2world(double u, double v) const override;
  Eigen::Vector2d world2cam(const Eigen::Vector3d &point) const override;

  void undistortImage(const cv::Mat &raw, cv::Mat &rectified) const;

private:
  double k1_, k2_, p1_, p2_;
  bool distorted_;
  // Single-precision copies for OpenCV; the reference data was made at this precision.
  cv::Matx33f camera_matrix_;
  cv::Vec4f coefficients_;
  cv::Mat map1_, map2_;
};

// Kannala-Brandt fisheye. All-zero coefficients mean an ideal pinhole, not an equidistant lens.
class EquidistantCamera : public CameraModel
{
public:
  EquidistantCamera(int width, int height, double scale, double fx, double fy, double cx, double cy,
                    double k1 = 0.0, double k2 = 0.0, double k3 = 0.0, double k4 = 0.0);

  using CameraModel::cam2world;
  Eigen::Vector3d cam2world(double u, double v) const override;
  Eigen::Vector2d world2cam(const Eigen::Vector3d &point) const override;

private:
  // theta_d / theta
  double distortionFactor(double theta) const;

  double k1_, k2_, k3_, k4_;
  bool distorted_;
};

} // namespace fast_livo
