// SPDX-License-Identifier: GPL-2.0-only
#include "camera_model.h"

#include <cmath>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace fast_livo
{
namespace
{
// Below this radius the ratio of radii is 1 to double precision, and dividing would risk 0/0.
constexpr double kOnAxisRadius = 1e-8;
} // namespace

CameraModel::CameraModel(int width, int height, double scale, double fx, double fy, double cx,
                         double cy)
  : width_(static_cast<int>(width * scale)), height_(static_cast<int>(height * scale)),
    scale_(scale), fx_(fx * scale), fy_(fy * scale), cx_(cx * scale), cy_(cy * scale)
{
}

bool CameraModel::isInFrame(const Eigen::Vector2i &px, int border) const
{
  return px.x() >= border && px.x() < width_ - border && px.y() >= border &&
         px.y() < height_ - border;
}

PinholeCamera::PinholeCamera(int width, int height, double scale, double fx, double fy, double cx,
                             double cy, double k1, double k2, double p1, double p2)
  : CameraModel(width, height, scale, fx, fy, cx, cy), k1_(k1), k2_(k2), p1_(p1), p2_(p2),
    distorted_(k1 != 0.0 || k2 != 0.0 || p1 != 0.0 || p2 != 0.0),
    camera_matrix_(static_cast<float>(this->fx()), 0.0f, static_cast<float>(this->cx()),
                   0.0f, static_cast<float>(this->fy()), static_cast<float>(this->cy()),
                   0.0f, 0.0f, 1.0f),
    coefficients_(static_cast<float>(k1), static_cast<float>(k2), static_cast<float>(p1),
                  static_cast<float>(p2))
{
  if (distorted_)
  {
    cv::initUndistortRectifyMap(camera_matrix_, coefficients_, cv::noArray(), camera_matrix_,
                                cv::Size(this->width(), this->height()), CV_16SC2, map1_, map2_);
  }
}

Eigen::Vector3d PinholeCamera::cam2world(double u, double v) const
{
  Eigen::Vector2d plane;
  if (distorted_)
  {
    // Headers over stack points: this runs per feature, so no heap allocation here.
    cv::Point2f pixel(static_cast<float>(u), static_cast<float>(v));
    cv::Point2f normalised;
    const cv::Mat src(1, 1, CV_32FC2, &pixel);
    cv::Mat dst(1, 1, CV_32FC2, &normalised);
    cv::undistortPoints(src, dst, camera_matrix_, coefficients_);
    plane = Eigen::Vector2d(normalised.x, normalised.y);
  }
  else
  {
    plane = toPlane(u, v);
  }
  return Eigen::Vector3d(plane.x(), plane.y(), 1.0).normalized();
}

Eigen::Vector2d PinholeCamera::world2cam(const Eigen::Vector3d &point) const
{
  const double x = point.x() / point.z();
  const double y = point.y() / point.z();
  if (!distorted_)
  {
    return toPixel(x, y);
  }
  // Evaluation order (expanded powers, term order) is kept for bit-exact agreement.
  const double r2 = x * x + y * y;
  const double r4 = r2 * r2;
  const double radial = 1.0 + k1_ * r2 + k2_ * r4;
  const double xy2 = 2.0 * x * y;
  const double xd = x * radial + p1_ * xy2 + p2_ * (r2 + 2.0 * x * x);
  const double yd = y * radial + p1_ * (r2 + 2.0 * y * y) + p2_ * xy2;
  return toPixel(xd, yd);
}

void PinholeCamera::undistortImage(const cv::Mat &raw, cv::Mat &rectified) const
{
  if (!distorted_)
  {
    rectified = raw.clone();
    return;
  }
  cv::remap(raw, rectified, map1_, map2_, cv::INTER_LINEAR);
}

EquidistantCamera::EquidistantCamera(int width, int height, double scale, double fx, double fy,
                                     double cx, double cy, double k1, double k2, double k3,
                                     double k4)
  : CameraModel(width, height, scale, fx, fy, cx, cy), k1_(k1), k2_(k2), k3_(k3), k4_(k4),
    distorted_(k1 != 0.0 || k2 != 0.0 || k3 != 0.0 || k4 != 0.0)
{
}

double EquidistantCamera::distortionFactor(double theta) const
{
  const double t2 = theta * theta;
  // Expanded powers rather than Horner, for bit-exact agreement.
  const double t4 = t2 * t2;
  const double t6 = t4 * t2;
  const double t8 = t4 * t4;
  return 1.0 + k1_ * t2 + k2_ * t4 + k3_ * t6 + k4_ * t8;
}

Eigen::Vector3d EquidistantCamera::cam2world(double u, double v) const
{
  Eigen::Vector2d plane = toPlane(u, v);
  const double theta_d = std::sqrt(plane.x() * plane.x() + plane.y() * plane.y());
  if (distorted_ && theta_d > kOnAxisRadius)
  {
    double theta = theta_d;
    for (int i = 0; i < 5; ++i)
    {
      theta = theta_d / distortionFactor(theta);
    }
    plane *= std::tan(theta) / theta_d;
  }
  return Eigen::Vector3d(plane.x(), plane.y(), 1.0).normalized();
}

Eigen::Vector2d EquidistantCamera::world2cam(const Eigen::Vector3d &point) const
{
  double x = point.x() / point.z();
  double y = point.y() / point.z();
  const double r = std::sqrt(x * x + y * y);
  if (distorted_ && r > kOnAxisRadius)
  {
    const double theta = std::atan(r);
    const double ratio = theta * distortionFactor(theta) / r;
    x *= ratio;
    y *= ratio;
  }
  return toPixel(x, y);
}

} // namespace fast_livo
