// SPDX-License-Identifier: GPL-2.0-only
#include "fast_livo/core/config.h"
#include "fast_livo/core/estimator.h"
#include "fast_livo/core/logger.h"
#include "fast_livo/core/preprocess.h"

#include "vio.h"
#include "voxel_map.h"

#include <Eigen/Core>
#include <cmath>
#include <gtest/gtest.h>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

namespace fast_livo
{
namespace
{

class RecordingLogger final : public Logger
{
public:
  explicit RecordingLogger(LogLevel min_level = LogLevel::Debug) : min_level_(min_level) {}

  bool isEnabled(LogLevel level) const override { return level >= min_level_; }

  void log(LogLevel level, const std::string &msg) override
  {
    std::lock_guard<std::mutex> lock(mu_);
    records_.emplace_back(level, msg);
  }

  bool hasLevelContaining(LogLevel level, const std::string &substr) const
  {
    std::lock_guard<std::mutex> lock(mu_);
    for (const auto &r : records_)
    {
      if (r.first == level && r.second.find(substr) != std::string::npos)
      {
        return true;
      }
    }
    return false;
  }

private:
  LogLevel min_level_;
  mutable std::mutex mu_;
  std::vector<std::pair<LogLevel, std::string>> records_;
};

Config makeSyntheticLivoConfig(bool colmap_output_en = false)
{
  Config cfg;
  cfg.common.img_en = 1;
  cfg.common.lidar_en = 1;
  cfg.imu.imu_en = true;
  cfg.imu.imu_int_frame = 3;
  cfg.preprocess.lidar_type = LidarType::Avia;
  cfg.preprocess.scan_line = 6;
  cfg.preprocess.blind = 0.5;
  cfg.preprocess.point_filter_num = 1;
  cfg.preprocess.filter_size_surf = 0.2;
  cfg.camera.model = "Pinhole";
  cfg.camera.width = 640;
  cfg.camera.height = 480;
  cfg.camera.scale = 1.0;
  cfg.camera.fx = 500.0;
  cfg.camera.fy = 500.0;
  cfg.camera.cx = 320.0;
  cfg.camera.cy = 240.0;
  cfg.vio.grid_size = 40;
  cfg.vio.grid_n_height = 12;
  cfg.vio.patch_size = 8;
  cfg.vio.patch_pyrimid_level = 3;
  cfg.vio.max_iterations = 2;
  cfg.vio.raycast_en = false;
  cfg.pcd_save.colmap_output_en = colmap_output_en;
  cfg.lio.voxel_size = 1.0;
  cfg.lio.max_layer = 2;
  cfg.lio.layer_init_num = {4, 4, 4, 4, 4};
  cfg.lio.max_points_num = 50;
  cfg.lio.min_eigen_value = 0.05;
  cfg.num_threads = 1;
  return cfg;
}

PointCloudPtr makePlanarCloud(int n_x = 20, int n_y = 20, float z_base = 3.0f)
{
  PointCloudPtr cloud(new PointCloud());
  cloud->reserve(static_cast<size_t>(n_x * n_y));
  for (int ix = 0; ix < n_x; ++ix)
  {
    for (int iy = 0; iy < n_y; ++iy)
    {
      Point p{};
      p.x = -1.5f + 0.15f * static_cast<float>(ix);
      p.y = -1.5f + 0.15f * static_cast<float>(iy);
      p.z = z_base + 0.0005f * static_cast<float>((ix + iy) % 2);
      p.intensity = 100.0f;
      p.curvature = 10.0f + static_cast<float>(ix * n_y + iy) * 0.2f; // ms
      cloud->points.push_back(p);
    }
  }
  cloud->width = static_cast<uint32_t>(cloud->points.size());
  cloud->height = 1;
  return cloud;
}

cv::Mat makeTexturedImage(int width = 640, int height = 480)
{
  cv::Mat img(height, width, CV_8UC3, cv::Scalar(40, 40, 40));
  for (int y = 0; y < height; y += 8)
  {
    for (int x = 0; x < width; x += 8)
    {
      const int v = ((x / 8 + y / 8) % 2 == 0) ? 230 : 30;
      cv::rectangle(img, cv::Point(x, y), cv::Point(x + 6, y + 6), cv::Scalar(v, v, v), cv::FILLED);
    }
  }
  return img;
}

TEST(CoreHygieneTest, VoxelMapManagerTeardownAndNonCopyable)
{
  static_assert(!std::is_copy_constructible_v<VoxelMapManager>, "VoxelMapManager must be non-copyable");
  static_assert(!std::is_copy_assignable_v<VoxelMapManager>, "VoxelMapManager must be non-copy-assignable");
  static_assert(!std::is_copy_constructible_v<VoxelOctoTree>, "VoxelOctoTree must be non-copyable");
  static_assert(!std::is_copy_assignable_v<VoxelOctoTree>, "VoxelOctoTree must be non-copy-assignable");

  Config cfg = makeSyntheticLivoConfig();
  VoxelMapConfig vcfg = makeVoxelMapConfig(cfg);
  vcfg.max_voxel_size_ = 1.0;
  vcfg.max_layer_ = 2;
  vcfg.layer_init_num_ = {3, 3, 3, 3, 3};
  vcfg.max_points_num_ = 10;
  vcfg.planner_threshold_ = 0.001;

  auto logger = std::make_shared<RecordingLogger>(LogLevel::Info);
  {
    VoxelMapManager mgr(vcfg);
    mgr.set_logger(logger);
    mgr.extR_ = Eigen::Matrix3d::Identity();
    mgr.extT_ = Eigen::Vector3d::Zero();
    mgr.feats_down_world_->clear();
    mgr.feats_down_body_->clear();
    // Build a non-planar 3D cluster to force octree subdivision (cut_octo_tree).
    for (int ix = 0; ix < 4; ++ix)
    {
      for (int iy = 0; iy < 4; ++iy)
      {
        for (int iz = 0; iz < 2; ++iz)
        {
          PointType p{};
          p.x = 0.1f + 0.2f * static_cast<float>(ix);
          p.y = 0.1f + 0.2f * static_cast<float>(iy);
          p.z = 0.1f + 0.4f * static_cast<float>(iz);
          mgr.feats_down_world_->points.push_back(p);
          mgr.feats_down_body_->points.push_back(p);
        }
      }
    }
    mgr.feats_down_size_ = static_cast<int>(mgr.feats_down_world_->points.size());
    mgr.BuildVoxelMap();
    ASSERT_FALSE(mgr.voxel_map_.empty());

    std::vector<pointWithVar> updates;
    for (const auto &p : mgr.feats_down_world_->points)
    {
      pointWithVar pv;
      pv.point_w = Eigen::Vector3d(p.x, p.y, p.z + 0.05);
      pv.var = Eigen::Matrix3d::Identity() * 0.01;
      updates.push_back(pv);
    }
    mgr.UpdateVoxelMap(updates);
  }
  // ASan+LSan checks zero leaks from VoxelMapManager / VoxelOctoTree / VoxelPlane on scope exit.
  SUCCEED();
}

TEST(CoreHygieneTest, EquidistantColmapNullGuardLogsError)
{
  Config cfg = makeSyntheticLivoConfig(/*colmap_output_en=*/true);
  cfg.camera.model = "EquidistantCamera";
  cfg.camera.distortion = {0.01, -0.005, 0.0, 0.0};

  auto logger = std::make_shared<RecordingLogger>(LogLevel::Debug);
  EXPECT_NO_THROW({ Estimator est(cfg, logger); });
  EXPECT_TRUE(logger->hasLevelContaining(LogLevel::Error, "Pinhole") ||
              logger->hasLevelContaining(LogLevel::Error, "colmap"));

  // Direct defense-in-depth check on VIOManager::dumpDataForColmap() when pinhole_cam == nullptr.
  VIOManager vio;
  vio.set_logger(logger);
  vio.set_debug_output(true, "/tmp/unused_colmap_dir");
  vio.pinhole_cam = nullptr;
  EXPECT_NO_THROW(vio.dumpDataForColmap());
}

TEST(CoreHygieneTest, PreprocessEmptyCloudsAndDisB)
{
  for (bool feat_en : {false, true})
  {
    PreprocessConfig pcfg;
    pcfg.scan_line = 16;
    pcfg.blind = 1.0;
    pcfg.point_filter_num = 1;
    pcfg.feature_extract_enabled = feat_en;

    {
      pcfg.lidar_type = LidarType::Avia;
      Preprocess pp(pcfg);
      LivoxScan empty;
      empty.header_time = 1.0;
      const LidarScan out = pp.process(empty);
      ASSERT_NE(out.points, nullptr);
      EXPECT_TRUE(out.points->empty());

      // All-blind Avia cloud with feature_extract_enabled.
      if (feat_en)
      {
        LivoxScan blind;
        blind.header_time = 2.0;
        for (int i = 0; i < 20; ++i)
        {
          blind.points.push_back(LivoxPoint{static_cast<uint32_t>(i * 1000),
                                            0.05f * static_cast<float>(i % 3 + 1),
                                            0.01f, 0.0f, 10, 0x10, 0});
        }
        const LidarScan bout = pp.process(blind);
        ASSERT_NE(bout.points, nullptr);
      }
    }
    {
      pcfg.lidar_type = LidarType::Oust64;
      Preprocess pp(pcfg);
      pcl::PointCloud<ouster_ros::Point> empty;
      const LidarScan out = pp.process(1.0, empty);
      ASSERT_NE(out.points, nullptr);
      EXPECT_TRUE(out.points->empty());

      // All-blind Oust64 cloud (tests linesize < 2 guard and bounded give_feature).
      if (feat_en)
      {
        pcl::PointCloud<ouster_ros::Point> blind;
        for (int i = 0; i < 10; ++i)
        {
          ouster_ros::Point p{};
          p.x = 0.1f;
          p.y = 0.1f;
          p.z = 0.0f;
          p.ring = 0;
          p.t = static_cast<uint32_t>(i * 1000);
          blind.push_back(p);
        }
        const LidarScan bout = pp.process(2.0, blind);
        ASSERT_NE(bout.points, nullptr);
      }
    }
    {
      pcfg.lidar_type = LidarType::Velo16;
      Preprocess pp(pcfg);
      pcl::PointCloud<velodyne_ros::Point> empty;
      const LidarScan out = pp.process(1.0, empty);
      ASSERT_NE(out.points, nullptr);
      EXPECT_TRUE(out.points->empty());
    }
    {
      pcfg.lidar_type = LidarType::Xt32;
      Preprocess pp(pcfg);
      pcl::PointCloud<xt32_ros::Point> empty;
      const LidarScan out = pp.process(1.0, empty);
      ASSERT_NE(out.points, nullptr);
      EXPECT_TRUE(out.points->empty());
    }
    {
      pcfg.lidar_type = LidarType::Pandar128;
      Preprocess pp(pcfg);
      pcl::PointCloud<Pandar128_ros::Point> empty;
      const LidarScan out = pp.process(1.0, empty);
      ASSERT_NE(out.points, nullptr);
      EXPECT_TRUE(out.points->empty());
    }
    {
      pcfg.lidar_type = LidarType::Robosense;
      Preprocess pp(pcfg);
      pcl::PointCloud<robosense_ros::Point> empty;
      const LidarScan out = pp.process(1.0, empty);
      ASSERT_NE(out.points, nullptr);
      EXPECT_TRUE(out.points->empty());
    }
    {
      pcfg.lidar_type = LidarType::L515;
      Preprocess pp(pcfg);
      pcl::PointCloud<pcl::PointXYZRGB> empty;
      const LidarScan out = pp.process(1.0, empty);
      ASSERT_NE(out.points, nullptr);
      EXPECT_TRUE(out.points->empty());
    }
  }

  // Estimator::addLidar() rejects empty clouds across all LidarTypes.
  for (LidarType type : {LidarType::Avia, LidarType::Oust64})
  {
    Config cfg = makeSyntheticLivoConfig();
    cfg.common.img_en = 0;
    cfg.preprocess.lidar_type = type;
    auto logger = std::make_shared<RecordingLogger>(LogLevel::Debug);
    Estimator est(cfg, logger);

    LidarScan empty;
    empty.header_time = 10.0;
    empty.points.reset(new PointCloud());
    est.addLidar(empty);
    EXPECT_FALSE(est.step().has_value());
    EXPECT_TRUE(logger->hasLevelContaining(LogLevel::Warn, "empty point cloud"));
  }
}

std::vector<StepResult> feedSyntheticSequence(Estimator &est, bool request_submap)
{
  std::vector<StepResult> results;
  OutputRequest req;
  req.visual_submap = request_submap;
  const cv::Mat img = makeTexturedImage();

  for (int f = 0; f < 10; ++f)
  {
    const double t0 = 100.0 + f * 0.1;
    LidarScan scan;
    scan.header_time = t0;
    scan.points = makePlanarCloud();
    est.addLidar(scan);

    for (int k = 0; k < 20; ++k)
    {
      ImuSample imu;
      imu.t = t0 + 0.005 * static_cast<double>(k);
      imu.acc = Eigen::Vector3d(0.0, 0.0, 9.81);
      imu.gyr = Eigen::Vector3d::Zero();
      est.addImu(imu);
    }

    Image im;
    im.t = t0 + 0.05;
    im.bgr = img.clone();
    est.addImage(im);

    while (auto r = est.step(req))
    {
      results.push_back(std::move(*r));
    }
  }
  return results;
}

TEST(CoreHygieneTest, VisualSubmapGatedByOutputRequest)
{
  {
    Config cfg = makeSyntheticLivoConfig();
    auto logger = std::make_shared<RecordingLogger>(LogLevel::Info);
    Estimator est(cfg, logger);
    const auto results = feedSyntheticSequence(est, /*request_submap=*/false);
    ASSERT_FALSE(results.empty());
    bool saw_vio = false;
    for (const auto &r : results)
    {
      EXPECT_EQ(r.visual_submap, nullptr);
      if (r.stage == Stage::Vio) saw_vio = true;
    }
    EXPECT_TRUE(saw_vio);
    EXPECT_TRUE(logger->hasLevelContaining(LogLevel::Info, "IMU init done:"));
  }

  {
    Config cfg = makeSyntheticLivoConfig();
    auto logger = std::make_shared<RecordingLogger>(LogLevel::Info);
    Estimator est(cfg, logger);
    const auto results = feedSyntheticSequence(est, /*request_submap=*/true);
    bool saw_vio_submap = false;
    bool saw_non_empty_submap = false;
    for (const auto &r : results)
    {
      if (r.stage == Stage::Vio)
      {
        ASSERT_NE(r.visual_submap, nullptr);
        if (!r.visual_submap->empty()) saw_non_empty_submap = true;
        for (const auto &p : r.visual_submap->points)
        {
          EXPECT_TRUE(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z));
        }
        saw_vio_submap = true;
      }
      else
      {
        EXPECT_EQ(r.visual_submap, nullptr);
      }
    }
    EXPECT_TRUE(saw_vio_submap);
    EXPECT_TRUE(saw_non_empty_submap);
  }
}

std::vector<StepResult> feedPreprocessedSequence(Preprocess &pp, Estimator &est)
{
  std::vector<StepResult> results;
  OutputRequest req;
  const cv::Mat img = makeTexturedImage();

  for (int f = 0; f < 10; ++f)
  {
    const double t0 = 100.0 + f * 0.1;
    LivoxScan raw;
    raw.header_time = t0;
    raw.points.reserve(100);
    for (int ix = 0; ix < 10; ++ix)
    {
      for (int iy = 0; iy < 10; ++iy)
      {
        LivoxPoint p{};
        p.x = -2.0f + 0.4f * static_cast<float>(ix);
        p.y = -2.0f + 0.4f * static_cast<float>(iy);
        p.z = 3.0f + 0.001f * static_cast<float>((ix + iy) % 3);
        p.reflectivity = 100;
        p.tag = 0x10;
        p.line = static_cast<uint8_t>((ix + iy) % 6);
        p.offset_time = static_cast<uint32_t>((10.0 + static_cast<double>(ix * 10 + iy) * 0.5) * 1e6);
        raw.points.push_back(p);
      }
    }
    est.addLidar(pp.process(raw));

    for (int k = 0; k < 20; ++k)
    {
      ImuSample imu;
      imu.t = t0 + 0.005 * static_cast<double>(k);
      imu.acc = Eigen::Vector3d(0.0, 0.0, 9.81);
      imu.gyr = Eigen::Vector3d::Zero();
      est.addImu(imu);
    }

    Image im;
    im.t = t0 + 0.05;
    im.bgr = img.clone();
    est.addImage(im);

    while (auto r = est.step(req))
    {
      results.push_back(std::move(*r));
    }
  }
  return results;
}

TEST(CoreHygieneTest, VioDoesNotWaitForNextScan)
{
  const Config cfg = makeSyntheticLivoConfig();
  Preprocess pp(cfg.preprocess);
  Estimator est(cfg, std::make_shared<RecordingLogger>(LogLevel::Error));
  const std::vector<StepResult> r = feedPreprocessedSequence(pp, est);

  // Nothing arrives after the last image, so its VIO update has to follow the LIO update directly.
  ASSERT_GE(r.size(), 2u);
  EXPECT_EQ(r[r.size() - 2].stage, Stage::Lio);
  EXPECT_EQ(r.back().stage, Stage::Vio);
}

TEST(CoreHygieneTest, MultiInstanceCoreDeterminism)
{
  Config cfg1 = makeSyntheticLivoConfig();
  Config cfg2 = makeSyntheticLivoConfig();
  auto logger1 = std::make_shared<RecordingLogger>(LogLevel::Error);
  auto logger2 = std::make_shared<RecordingLogger>(LogLevel::Error);

  std::vector<StepResult> r1, r2;
  std::thread t1([&]() {
    Preprocess pp(cfg1.preprocess);
    Estimator est(cfg1, logger1);
    r1 = feedPreprocessedSequence(pp, est);
  });
  std::thread t2([&]() {
    Preprocess pp(cfg2.preprocess);
    Estimator est(cfg2, logger2);
    r2 = feedPreprocessedSequence(pp, est);
  });
  t1.join();
  t2.join();

  ASSERT_FALSE(r1.empty());
  ASSERT_EQ(r1.size(), r2.size());
  for (size_t i = 0; i < r1.size(); ++i)
  {
    EXPECT_EQ(r1[i].stage, r2[i].stage);
    EXPECT_DOUBLE_EQ(r1[i].state.t, r2[i].state.t);
    EXPECT_TRUE(r1[i].state.p.isApprox(r2[i].state.p, 0.0)) << "pose mismatch at step " << i;
    EXPECT_TRUE(r1[i].state.R.isApprox(r2[i].state.R, 0.0)) << "rot mismatch at step " << i;
  }
}

// Quick guard only: this small scene never triggered the old float-reduction mismatch; full bags do.
TEST(CoreHygieneTest, ThreadCountDoesNotChangeResults)
{
  auto run = [](int num_threads) {
    Config cfg = makeSyntheticLivoConfig();
    cfg.num_threads = num_threads;
    cfg.vio.grid_size = 10; // more visual points per thread
    cfg.vio.max_iterations = 5;
    Preprocess pp(cfg.preprocess);
    Estimator est(cfg, std::make_shared<RecordingLogger>(LogLevel::Error));
    return feedPreprocessedSequence(pp, est);
  };

  const std::vector<StepResult> ref = run(1);
  ASSERT_FALSE(ref.empty());
  for (int rep = 0; rep < 20; ++rep)
  {
    const std::vector<StepResult> r = run(4);
    ASSERT_EQ(ref.size(), r.size());
    for (size_t i = 0; i < ref.size(); ++i)
    {
      EXPECT_EQ(ref[i].stage, r[i].stage);
      EXPECT_TRUE(ref[i].state.p == r[i].state.p) << "pose mismatch at step " << i << ", repeat " << rep;
      EXPECT_TRUE(ref[i].state.R == r[i].state.R) << "rot mismatch at step " << i << ", repeat " << rep;
    }
  }
}

void configureVio(VIOManager &vio, const Config &cfg, StatesGroup &state, StatesGroup &state_propagat)
{
  vio.grid_size = cfg.vio.grid_size;
  vio.grid_n_height = cfg.vio.grid_n_height;
  vio.patch_size = cfg.vio.patch_size;
  vio.patch_pyrimid_level = cfg.vio.patch_pyrimid_level;
  vio.max_iterations = cfg.vio.max_iterations;
  vio.img_point_cov = 100.0;
  vio.outlier_threshold = 1e9;
  vio.normal_en = true;
  vio.inverse_composition_en = false;
  vio.raycast_en = false;
  vio.exposure_estimate_en = false;
  vio.state = &state;
  vio.state_propagat = &state_propagat;
  vio.setImuToLidarExtrinsic(V3D::Zero(), M3D::Identity());
  vio.setLidarToCameraExtrinsic(M3D::Identity(), V3D::Zero());
}

std::vector<pointWithVar> makePlanarPoints(float z)
{
  std::vector<pointWithVar> pg;
  const PointCloudPtr cloud = makePlanarCloud(20, 20, z);
  for (const auto &p : cloud->points)
  {
    pointWithVar pv;
    pv.point_w = V3D(p.x, p.y, p.z);
    pv.normal = V3D(0.0, 0.0, -1.0);
    pv.var = M3D::Identity() * 1e-4;
    pg.push_back(pv);
  }
  return pg;
}

// Drives VIOManager directly (Estimator hides feat_map) and checks which buffer every live Feature keeps.
void expectFeatureImageBuffers(bool inverse_composition_en)
{
  const Config cfg = makeSyntheticLivoConfig();
  StatesGroup state, state_propagat;
  VIOManager vio;
  configureVio(vio, cfg, state, state_propagat);
  vio.inverse_composition_en = inverse_composition_en;
  vio.initCamera(cfg.camera);
  vio.initializeVIO();

  std::vector<pointWithVar> pg = makePlanarPoints(3.0f);
  const std::unordered_map<VOXEL_LOCATION, VoxelOctoTree *> plane_map;

  const size_t pixels = static_cast<size_t>(cfg.camera.width) * cfg.camera.height;
  const size_t pad = size_t(vio.patch_size + 4) * (1 << (vio.patch_pyrimid_level + 1)) * (cfg.camera.width + 1);
  const size_t expected_size = inverse_composition_en ? pixels + 2 * pad : pixels;

  cv::Mat gray;
  cv::cvtColor(makeTexturedImage(), gray, cv::COLOR_BGR2GRAY);

  for (int f = 0; f < 3; ++f)
  {
    // Move far enough between frames that updateVisualMapPoints() adds observations too.
    state.pos_end = V3D(0.55 * f, 0.0, 0.0);
    state.cov.setIdentity();
    state.cov *= 1e-12;
    state_propagat = state;
    // The last frame is single-channel: features must not borrow the caller's memory.
    const cv::Mat caller = f == 2 ? gray.clone() : makeTexturedImage();
    cv::Mat img = caller;
    vio.processFrame(img, pg, plane_map, 0.1 * f);

    for (const auto &voxel : vio.feat_map)
    {
      for (const VisualPoint *pt : voxel.second->voxel_points)
      {
        for (const Feature *ftr : pt->obs_) { EXPECT_NE(ftr->img_.datastart, caller.datastart); }
      }
    }
  }

  std::map<int, const uchar *> frame_buffer;
  size_t features = 0, revisited_points = 0;
  for (const auto &voxel : vio.feat_map)
  {
    for (const VisualPoint *pt : voxel.second->voxel_points)
    {
      if (pt->obs_.size() > 1) ++revisited_points;
      for (const Feature *ftr : pt->obs_)
      {
        ++features;
        ASSERT_NE(ftr->img_.u, nullptr);
        ASSERT_EQ(ftr->img_.u->size, expected_size);
        const auto it = frame_buffer.emplace(ftr->id_, ftr->img_.data).first;
        ASSERT_EQ(it->second, ftr->img_.data) << "features of frame " << ftr->id_ << " do not share one buffer";
      }
    }
  }
  EXPECT_GT(features, frame_buffer.size());
  EXPECT_GT(frame_buffer.size(), 1u);
  EXPECT_GT(revisited_points, 0u);
}

TEST(CoreHygieneTest, FeaturesKeepUnpaddedFrameImage) { expectFeatureImageBuffers(/*inverse_composition_en=*/false); }

TEST(CoreHygieneTest, FeaturesKeepPaddedImageForInverseComposition)
{
  expectFeatureImageBuffers(/*inverse_composition_en=*/true);
}

TEST(CoreHygieneTest, RejectPointsBehindCamera)
{
  // Number of visual points after one frame that sees only a plane at depth z.
  auto count = [](float z, bool reject) {
    const Config cfg = makeSyntheticLivoConfig();
    StatesGroup state, state_propagat;
    VIOManager vio;
    configureVio(vio, cfg, state, state_propagat);
    vio.reject_points_behind_camera = reject;
    vio.initCamera(cfg.camera);
    vio.initializeVIO();

    std::vector<pointWithVar> pg = makePlanarPoints(z);
    cv::Mat img = makeTexturedImage();
    vio.processFrame(img, pg, {}, 0.0);
    size_t n = 0;
    for (const auto &voxel : vio.feat_map) { n += voxel.second->voxel_points.size(); }
    return n;
  };

  EXPECT_GT(count(-3.0f, false), 0u); // upstream behaviour, the default
  EXPECT_EQ(count(-3.0f, true), 0u);
  EXPECT_GT(count(3.0f, false), 0u);
  EXPECT_EQ(count(3.0f, true), count(3.0f, false));
}

} // namespace
} // namespace fast_livo
