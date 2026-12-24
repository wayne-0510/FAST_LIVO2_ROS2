// SPDX-License-Identifier: GPL-2.0-only
#include "se3.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <string>

#ifndef FAST_LIVO_TEST_DATA_DIR
#error "FAST_LIVO_TEST_DATA_DIR must be defined"
#endif

namespace
{

constexpr double kUlpMultiplier = 8.0;

double ScaleTol(double op_scale)
{
  return kUlpMultiplier * std::numeric_limits<double>::epsilon() * std::max(1.0, op_scale);
}

bool ReadMat3(std::istream& is, Eigen::Matrix3d& m)
{
  for (int r = 0; r < 3; ++r)
  {
    for (int c = 0; c < 3; ++c)
    {
      if (!(is >> m(r, c)))
      {
        return false;
      }
    }
  }
  return true;
}

bool ReadVec3(std::istream& is, Eigen::Vector3d& v)
{
  return static_cast<bool>(is >> v(0) >> v(1) >> v(2));
}

template <typename Derived>
void CheckElements(const Eigen::MatrixBase<Derived>& actual,
                   const Eigen::MatrixBase<Derived>& expected,
                   double op_scale,
                   bool use_element_scale,
                   const char* label,
                   int sample,
                   double& max_abs_err,
                   double& max_ratio)
{
  for (Eigen::Index r = 0; r < expected.rows(); ++r)
  {
    for (Eigen::Index c = 0; c < expected.cols(); ++c)
    {
      const double err = std::abs(actual(r, c) - expected(r, c));
      const double tol = ScaleTol(use_element_scale ? std::abs(expected(r, c)) : op_scale);
      max_abs_err = std::max(max_abs_err, err);
      max_ratio = std::max(max_ratio, err / tol);
      ASSERT_LE(err, tol) << label << " sample " << sample << " (" << r << "," << c << ")"
                          << " actual=" << actual(r, c) << " expected=" << expected(r, c)
                          << " tol=" << tol;
    }
  }
}

} // namespace

TEST(SE3Equivalence, Random)
{
  const std::string path = std::string(FAST_LIVO_TEST_DATA_DIR) + "/se3_golden_random.txt";
  std::ifstream in(path);
  ASSERT_TRUE(in.is_open()) << "Failed to open " << path;

  int count = 0;
  ASSERT_TRUE(static_cast<bool>(in >> count));
  ASSERT_EQ(count, 500);

  double max_err_ctor_r = 0.0, max_err_ctor_t = 0.0;
  double max_err_mul_r = 0.0, max_err_mul_t = 0.0;
  double max_err_inv_r = 0.0, max_err_inv_t = 0.0;
  double max_err_pt = 0.0;
  double max_ratio = 0.0;

  for (int i = 0; i < count; ++i)
  {
    Eigen::Matrix3d R1, R2;
    Eigen::Vector3d t1, t2, p;
    Eigen::Matrix3d g_T1_R, g_T12_R, g_Tinv_R;
    Eigen::Vector3d g_T1_t, g_T12_t, g_Tinv_t, g_q;

    ASSERT_TRUE(ReadMat3(in, R1));
    ASSERT_TRUE(ReadVec3(in, t1));
    ASSERT_TRUE(ReadMat3(in, R2));
    ASSERT_TRUE(ReadVec3(in, t2));
    ASSERT_TRUE(ReadVec3(in, p));

    ASSERT_TRUE(ReadMat3(in, g_T1_R));
    ASSERT_TRUE(ReadVec3(in, g_T1_t));
    ASSERT_TRUE(ReadMat3(in, g_T12_R));
    ASSERT_TRUE(ReadVec3(in, g_T12_t));
    ASSERT_TRUE(ReadMat3(in, g_Tinv_R));
    ASSERT_TRUE(ReadVec3(in, g_Tinv_t));
    ASSERT_TRUE(ReadVec3(in, g_q));

    const fast_livo::SE3 T1(R1, t1);
    const fast_livo::SE3 T2(R2, t2);
    const fast_livo::SE3 T12 = T1 * T2;
    const fast_livo::SE3 Tinv = T1.inverse();
    const Eigen::Vector3d q = T1 * p;

    const double scale_inv_t = t1.lpNorm<1>();
    const double scale_mul_t = t1.lpNorm<Eigen::Infinity>() + t2.lpNorm<1>();
    const double scale_pt = t1.lpNorm<Eigen::Infinity>() + p.lpNorm<1>();

    CheckElements(T1.rotationMatrix(), g_T1_R, 1.0, false, "ctor_R", i, max_err_ctor_r, max_ratio);
    CheckElements(T1.translation(), g_T1_t, 1.0, true, "ctor_t", i, max_err_ctor_t, max_ratio);
    CheckElements(T12.rotationMatrix(), g_T12_R, 1.0, false, "mul_R", i, max_err_mul_r, max_ratio);
    CheckElements(T12.translation(), g_T12_t, scale_mul_t, false, "mul_t", i, max_err_mul_t, max_ratio);
    CheckElements(Tinv.rotationMatrix(), g_Tinv_R, 1.0, false, "inv_R", i, max_err_inv_r, max_ratio);
    CheckElements(Tinv.translation(), g_Tinv_t, scale_inv_t, false, "inv_t", i, max_err_inv_t, max_ratio);
    CheckElements(q, g_q, scale_pt, false, "pt", i, max_err_pt, max_ratio);
  }

  std::printf(
    "[SE3 random %d] max_err: ctor_R=%.3e ctor_t=%.3e mul_R=%.3e mul_t=%.3e inv_R=%.3e inv_t=%.3e pt=%.3e max_tol_ratio=%.3f\n",
    count, max_err_ctor_r, max_err_ctor_t, max_err_mul_r, max_err_mul_t, max_err_inv_r, max_err_inv_t, max_err_pt, max_ratio);
}

TEST(SE3Equivalence, YamlRcl4Configs)
{
  const std::string path = std::string(FAST_LIVO_TEST_DATA_DIR) + "/se3_golden_yaml_rcl.txt";
  std::ifstream in(path);
  ASSERT_TRUE(in.is_open()) << "Failed to open " << path;

  int num_configs = 0;
  int per_config = 0;
  ASSERT_TRUE(static_cast<bool>(in >> num_configs >> per_config));
  ASSERT_EQ(num_configs, 4);
  ASSERT_EQ(per_config, 100);

  for (int c = 0; c < num_configs; ++c)
  {
    std::string cfg_name;
    ASSERT_TRUE(static_cast<bool>(in >> cfg_name));

    double max_err_ctor_r = 0.0, max_err_ctor_t = 0.0;
    double max_err_rel_r = 0.0, max_err_rel_t = 0.0;
    double max_err_inv_r = 0.0, max_err_inv_t = 0.0;
    double max_err_pt = 0.0;
    double max_ratio = 0.0;

    for (int i = 0; i < per_config; ++i)
    {
      Eigen::Matrix3d Rcw1, Rcw2;
      Eigen::Vector3d Pcw1, Pcw2, p;
      Eigen::Matrix3d g_T1_R, g_Trel_R, g_Tinv_R;
      Eigen::Vector3d g_T1_t, g_Trel_t, g_Tinv_t, g_q;

      ASSERT_TRUE(ReadMat3(in, Rcw1));
      ASSERT_TRUE(ReadVec3(in, Pcw1));
      ASSERT_TRUE(ReadMat3(in, Rcw2));
      ASSERT_TRUE(ReadVec3(in, Pcw2));
      ASSERT_TRUE(ReadVec3(in, p));

      ASSERT_TRUE(ReadMat3(in, g_T1_R));
      ASSERT_TRUE(ReadVec3(in, g_T1_t));
      ASSERT_TRUE(ReadMat3(in, g_Trel_R));
      ASSERT_TRUE(ReadVec3(in, g_Trel_t));
      ASSERT_TRUE(ReadMat3(in, g_Tinv_R));
      ASSERT_TRUE(ReadVec3(in, g_Tinv_t));
      ASSERT_TRUE(ReadVec3(in, g_q));

      const fast_livo::SE3 T1(Rcw1, Pcw1);
      const fast_livo::SE3 T2(Rcw2, Pcw2);
      const fast_livo::SE3 T_cur_ref = T1 * T2.inverse();
      const fast_livo::SE3 Tinv = T1.inverse();
      const Eigen::Vector3d q = T1 * p;

      const double scale_inv_t = Pcw1.lpNorm<1>();
      const double scale_rel_t = Pcw1.lpNorm<Eigen::Infinity>() + Pcw2.lpNorm<1>();
      const double scale_pt = Pcw1.lpNorm<Eigen::Infinity>() + p.lpNorm<1>();

      CheckElements(T1.rotationMatrix(), g_T1_R, 1.0, false, cfg_name.c_str(), i, max_err_ctor_r, max_ratio);
      CheckElements(T1.translation(), g_T1_t, 1.0, true, cfg_name.c_str(), i, max_err_ctor_t, max_ratio);
      CheckElements(T_cur_ref.rotationMatrix(), g_Trel_R, 1.0, false, cfg_name.c_str(), i, max_err_rel_r, max_ratio);
      CheckElements(T_cur_ref.translation(), g_Trel_t, scale_rel_t, false, cfg_name.c_str(), i, max_err_rel_t, max_ratio);
      CheckElements(Tinv.rotationMatrix(), g_Tinv_R, 1.0, false, cfg_name.c_str(), i, max_err_inv_r, max_ratio);
      CheckElements(Tinv.translation(), g_Tinv_t, scale_inv_t, false, cfg_name.c_str(), i, max_err_inv_t, max_ratio);
      CheckElements(q, g_q, scale_pt, false, cfg_name.c_str(), i, max_err_pt, max_ratio);
    }

    std::printf(
      "[SE3 yaml_rcl %s %d] max_err: ctor_R=%.3e ctor_t=%.3e rel_R=%.3e rel_t=%.3e inv_R=%.3e inv_t=%.3e pt=%.3e max_tol_ratio=%.3f\n",
      cfg_name.c_str(), per_config, max_err_ctor_r, max_err_ctor_t, max_err_rel_r, max_err_rel_t, max_err_inv_r,
      max_err_inv_t, max_err_pt, max_ratio);
  }
}
