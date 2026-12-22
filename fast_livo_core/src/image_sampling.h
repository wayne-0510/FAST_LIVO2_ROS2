// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <cassert>
#include <cmath>
#include <opencv2/core.hpp>

namespace fast_livo
{

// Value of a CV_8UC1 image at column u, row v. The 2x2 neighbourhood must be inside.
inline float interpolateBilinear(const cv::Mat &img, float u, float v)
{
  assert(img.type() == CV_8UC1);
  const int x = static_cast<int>(u);
  const int y = static_cast<int>(v);
  const float a = u - x;
  const float b = v - y;
  // Names are top/bottom, left/right. The last weight is the remainder so the four sum to one.
  const float w_tl = (1.0f - a) * (1.0f - b);
  const float w_bl = (1.0f - a) * b;
  const float w_tr = a * (1.0f - b);
  const float w_br = 1.0f - w_tl - w_bl - w_tr;
  const uchar *top = img.ptr<uchar>(y) + x;
  const uchar *bottom = img.ptr<uchar>(y + 1) + x;
  // Summation order matters for bit-exact agreement with the reference data.
  return w_tl * top[0] + w_bl * bottom[0] + w_tr * top[1] + w_br * bottom[1];
}

// Smaller eigenvalue of the gradient matrix over the 8x8 window [u-4, u+3] x [v-4, v+3].
inline float shiTomasiScore(const cv::Mat &img, int u, int v)
{
  assert(img.type() == CV_8UC1);
  constexpr int kHalf = 4;
  if (u - kHalf < 1 || u + kHalf >= img.cols - 1 || v - kHalf < 1 || v + kHalf >= img.rows - 1)
  {
    return 0.0f;
  }

  float xx = 0.0f, yy = 0.0f, xy = 0.0f;
  for (int y = v - kHalf; y < v + kHalf; ++y)
  {
    const uchar *above = img.ptr<uchar>(y - 1);
    const uchar *row = img.ptr<uchar>(y);
    const uchar *below = img.ptr<uchar>(y + 1);
    for (int x = u - kHalf; x < u + kHalf; ++x)
    {
      const float dx = static_cast<float>(row[x + 1] - row[x - 1]);
      const float dy = static_cast<float>(below[x] - above[x]);
      xx += dx * dx;
      yy += dy * dy;
      xy += dx * dy;
    }
  }

  constexpr float kNorm = 2.0f * 64.0f;
  xx /= kNorm;
  yy /= kNorm;
  xy /= kNorm;
  const float trace = xx + yy;
  return 0.5f * (trace - std::sqrt(trace * trace - 4.0f * (xx * yy - xy * xy)));
}

} // namespace fast_livo
