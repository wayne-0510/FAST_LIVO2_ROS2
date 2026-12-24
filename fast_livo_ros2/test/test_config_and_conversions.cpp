// SPDX-License-Identifier: GPL-2.0-only
#include "fast_livo_ros2/config_loader.hpp"
#include "fast_livo_ros2/msg_conversions.hpp"
#include "fast_livo_ros2/trajectory_writer.hpp"

#include <gtest/gtest.h>
#include <opencv2/imgcodecs.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>
#include <rclcpp/rclcpp.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>

namespace fs = std::filesystem;

namespace
{

std::string configPath(const std::string &filename)
{
  const fs::path share = ament_index_cpp::get_package_share_directory("fast_livo_ros2");
  return (share / "config" / filename).string();
}

void expectConfigsEqual(const fast_livo::Config &a, const fast_livo::Config &b)
{
  EXPECT_EQ(a.common.img_en, b.common.img_en);
  EXPECT_EQ(a.common.lidar_en, b.common.lidar_en);
  EXPECT_EQ(a.common.ros_driver_bug_fix, b.common.ros_driver_bug_fix);

  EXPECT_TRUE(a.extrinsic.T_il.isApprox(b.extrinsic.T_il, 1e-15));
  EXPECT_TRUE(a.extrinsic.R_il.isApprox(b.extrinsic.R_il, 1e-15));
  EXPECT_TRUE(a.extrinsic.P_cl.isApprox(b.extrinsic.P_cl, 1e-15));
  EXPECT_TRUE(a.extrinsic.R_cl.isApprox(b.extrinsic.R_cl, 1e-15));

  EXPECT_DOUBLE_EQ(a.time_offset.imu_time_offset, b.time_offset.imu_time_offset);
  EXPECT_DOUBLE_EQ(a.time_offset.img_time_offset, b.time_offset.img_time_offset);
  EXPECT_DOUBLE_EQ(a.time_offset.lidar_time_offset, b.time_offset.lidar_time_offset);
  EXPECT_DOUBLE_EQ(a.time_offset.exposure_time_init, b.time_offset.exposure_time_init);

  EXPECT_EQ(a.preprocess.lidar_type, b.preprocess.lidar_type);
  EXPECT_EQ(a.preprocess.scan_line, b.preprocess.scan_line);
  EXPECT_DOUBLE_EQ(a.preprocess.blind, b.preprocess.blind);
  EXPECT_EQ(a.preprocess.point_filter_num, b.preprocess.point_filter_num);
  EXPECT_DOUBLE_EQ(a.preprocess.filter_size_surf, b.preprocess.filter_size_surf);
  EXPECT_EQ(a.preprocess.feature_extract_enabled, b.preprocess.feature_extract_enabled);
  EXPECT_EQ(a.preprocess.hilti_en, b.preprocess.hilti_en);

  EXPECT_EQ(a.imu.imu_en, b.imu.imu_en);
  EXPECT_EQ(a.imu.imu_int_frame, b.imu.imu_int_frame);
  EXPECT_DOUBLE_EQ(a.imu.acc_cov, b.imu.acc_cov);
  EXPECT_DOUBLE_EQ(a.imu.gyr_cov, b.imu.gyr_cov);
  EXPECT_EQ(a.imu.gravity_est_en, b.imu.gravity_est_en);
  EXPECT_EQ(a.imu.ba_bg_est_en, b.imu.ba_bg_est_en);

  EXPECT_EQ(a.uav.imu_rate_odom, b.uav.imu_rate_odom);
  EXPECT_EQ(a.uav.gravity_align_en, b.uav.gravity_align_en);

  EXPECT_EQ(a.lio.max_iterations, b.lio.max_iterations);
  EXPECT_DOUBLE_EQ(a.lio.dept_err, b.lio.dept_err);
  EXPECT_DOUBLE_EQ(a.lio.beam_err, b.lio.beam_err);
  EXPECT_DOUBLE_EQ(a.lio.min_eigen_value, b.lio.min_eigen_value);
  EXPECT_DOUBLE_EQ(a.lio.voxel_size, b.lio.voxel_size);
  EXPECT_EQ(a.lio.max_layer, b.lio.max_layer);
  EXPECT_EQ(a.lio.max_points_num, b.lio.max_points_num);
  EXPECT_EQ(a.lio.layer_init_num, b.lio.layer_init_num);
  EXPECT_DOUBLE_EQ(a.lio.sigma_num, b.lio.sigma_num);

  EXPECT_EQ(a.local_map.map_sliding_en, b.local_map.map_sliding_en);
  EXPECT_EQ(a.local_map.half_map_size, b.local_map.half_map_size);
  EXPECT_DOUBLE_EQ(a.local_map.sliding_thresh, b.local_map.sliding_thresh);

  EXPECT_EQ(a.vio.max_iterations, b.vio.max_iterations);
  EXPECT_DOUBLE_EQ(a.vio.img_point_cov, b.vio.img_point_cov);
  EXPECT_EQ(a.vio.patch_size, b.vio.patch_size);
  EXPECT_EQ(a.vio.patch_pyrimid_level, b.vio.patch_pyrimid_level);
  EXPECT_EQ(a.vio.normal_en, b.vio.normal_en);
  EXPECT_EQ(a.vio.raycast_en, b.vio.raycast_en);
  EXPECT_EQ(a.vio.inverse_composition_en, b.vio.inverse_composition_en);
  EXPECT_EQ(a.vio.exposure_estimate_en, b.vio.exposure_estimate_en);
  EXPECT_EQ(a.vio.reject_points_behind_camera, b.vio.reject_points_behind_camera);
  EXPECT_DOUBLE_EQ(a.vio.inv_expo_cov, b.vio.inv_expo_cov);
  EXPECT_DOUBLE_EQ(a.vio.outlier_threshold, b.vio.outlier_threshold);
  EXPECT_EQ(a.vio.grid_size, b.vio.grid_size);
  EXPECT_EQ(a.vio.grid_n_height, b.vio.grid_n_height);

  EXPECT_EQ(a.publish.dense_map_en, b.publish.dense_map_en);
  EXPECT_EQ(a.publish.pub_scan_num, b.publish.pub_scan_num);
  EXPECT_DOUBLE_EQ(a.publish.blind_rgb_points, b.publish.blind_rgb_points);
  EXPECT_EQ(a.publish.pub_effect_point_en, b.publish.pub_effect_point_en);
  EXPECT_EQ(a.publish.pub_plane_en, b.publish.pub_plane_en);

  EXPECT_EQ(a.pcd_save.pcd_save_en, b.pcd_save.pcd_save_en);
  EXPECT_EQ(a.pcd_save.type, b.pcd_save.type);
  EXPECT_EQ(a.pcd_save.interval, b.pcd_save.interval);
  EXPECT_DOUBLE_EQ(a.pcd_save.filter_size_pcd, b.pcd_save.filter_size_pcd);
  EXPECT_EQ(a.pcd_save.colmap_output_en, b.pcd_save.colmap_output_en);

  EXPECT_EQ(a.image_save.img_save_en, b.image_save.img_save_en);
  EXPECT_EQ(a.image_save.interval, b.image_save.interval);

  EXPECT_DOUBLE_EQ(a.debug.plot_time, b.debug.plot_time);
  EXPECT_EQ(a.debug.frame_cnt, b.debug.frame_cnt);
  EXPECT_EQ(a.debug.write_debug_files, b.debug.write_debug_files);

  EXPECT_EQ(a.camera.model, b.camera.model);
  EXPECT_EQ(a.camera.width, b.camera.width);
  EXPECT_EQ(a.camera.height, b.camera.height);
  EXPECT_DOUBLE_EQ(a.camera.scale, b.camera.scale);
  EXPECT_DOUBLE_EQ(a.camera.fx, b.camera.fx);
  EXPECT_DOUBLE_EQ(a.camera.fy, b.camera.fy);
  EXPECT_DOUBLE_EQ(a.camera.cx, b.camera.cx);
  EXPECT_DOUBLE_EQ(a.camera.cy, b.camera.cy);
  ASSERT_EQ(a.camera.distortion.size(), b.camera.distortion.size());
  for (size_t i = 0; i < a.camera.distortion.size(); ++i)
  {
    EXPECT_DOUBLE_EQ(a.camera.distortion[i], b.camera.distortion[i]);
  }
  EXPECT_EQ(a.num_threads, b.num_threads);
  EXPECT_EQ(a.output_dir, b.output_dir);
}

void expectAdaptersEqual(const fast_livo_ros2::Ros2AdapterParams &a,
                         const fast_livo_ros2::Ros2AdapterParams &b)
{
  EXPECT_EQ(a.frame_prefix, b.frame_prefix);
  EXPECT_EQ(a.frame_odom, b.frame_odom);
  EXPECT_EQ(a.frame_base, b.frame_base);
  EXPECT_EQ(a.frame_lidar, b.frame_lidar);
  EXPECT_EQ(a.frame_camera, b.frame_camera);
  EXPECT_EQ(a.path_max_poses, b.path_max_poses);
  EXPECT_EQ(a.path_stride, b.path_stride);
  EXPECT_EQ(a.input_qos, b.input_qos);
  EXPECT_EQ(a.input_queue_depth, b.input_queue_depth);
  EXPECT_EQ(a.queue_warn_size, b.queue_warn_size);
  EXPECT_EQ(a.image_transport, b.image_transport);
  EXPECT_EQ(a.offline_lidar_topic, b.offline_lidar_topic);
  EXPECT_EQ(a.offline_imu_topic, b.offline_imu_topic);
  EXPECT_EQ(a.offline_image_topic, b.offline_image_topic);
  EXPECT_EQ(a.eval_trajectory_output_path, b.eval_trajectory_output_path);
  EXPECT_EQ(a.eval_exact_trajectory_output_path, b.eval_exact_trajectory_output_path);
  EXPECT_EQ(a.eval_timings_output_path, b.eval_timings_output_path);
}

class Ros2ConfigTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok())
    {
      rclcpp::init(0, nullptr);
    }
  }
  static void TearDownTestSuite()
  {
    if (rclcpp::ok())
    {
      rclcpp::shutdown();
    }
  }
};

} // namespace

TEST_F(Ros2ConfigTest, YamlAndDeclareParity)
{
  for (const std::string &name : {"avia.yaml", "ntu_viral.yaml"})
  {
    const std::string path = configPath(name);
    fast_livo::Config cfg_yaml, cfg_node;
    fast_livo_ros2::Ros2AdapterParams ad_yaml, ad_node;
    fast_livo_ros2::loadConfigFromRos2Yaml(path, cfg_yaml, ad_yaml, "fast_livo");

    rclcpp::NodeOptions opts;
    opts.arguments({"--ros-args", "--params-file", path});
    auto node = std::make_shared<rclcpp::Node>("fast_livo", opts);
    fast_livo_ros2::declareAndLoadConfig(*node, cfg_node, ad_node);

    expectConfigsEqual(cfg_yaml, cfg_node);
    expectAdaptersEqual(ad_yaml, ad_node);
  }
}

TEST_F(Ros2ConfigTest, RejectsInvalidExtrinsicLength)
{
  const fs::path tmp = fs::temp_directory_path() / "fast_livo_bad_extrin.yaml";
  {
    std::ofstream ofs(tmp);
    ofs << "fast_livo:\n"
        << "  ros__parameters:\n"
        << "    common:\n"
        << "      img_en: 0\n"
        << "      lidar_en: 1\n"
        << "    extrin_calib:\n"
        << "      extrinsic_T: [1.0, 2.0]\n";
  }
  fast_livo::Config cfg;
  fast_livo_ros2::Ros2AdapterParams ad;
  EXPECT_THROW(fast_livo_ros2::loadConfigFromRos2Yaml(tmp.string(), cfg, ad), std::runtime_error);
  fs::remove(tmp);
}

TEST_F(Ros2ConfigTest, LayeredYamlOverrideDeepMerge)
{
  const std::string base = configPath("avia.yaml");
  const std::string dev_profile = configPath("profiles/dev_eval.yaml");
  const std::string orin_profile = configPath("profiles/companion_orin.yaml");

  // avia.yaml + dev_eval.yaml
  {
    fast_livo::Config cfg;
    fast_livo_ros2::Ros2AdapterParams ad;
    fast_livo_ros2::loadConfigFromRos2Yaml(base, {dev_profile}, cfg, ad, "fast_livo");
    EXPECT_EQ(cfg.num_threads, 1);
    EXPECT_FALSE(cfg.local_map.map_sliding_en);
    EXPECT_FALSE(cfg.uav.imu_rate_odom);
    EXPECT_EQ(ad.path_max_poses, 0);
    EXPECT_EQ(ad.path_stride, 1);
    EXPECT_EQ(ad.input_qos, "reliable");
    EXPECT_EQ(ad.input_queue_depth, 1000);
    EXPECT_EQ(ad.frame_prefix, "");
    // Deep merge preserves base camera intrinsics and extrinsics
    EXPECT_GT(cfg.camera.width, 0);
    EXPECT_GT(cfg.camera.fx, 0.0);
  }

  // avia.yaml + companion_orin.yaml
  {
    fast_livo::Config cfg;
    fast_livo_ros2::Ros2AdapterParams ad;
    fast_livo_ros2::loadConfigFromRos2Yaml(base, {orin_profile}, cfg, ad, "fast_livo");
    EXPECT_EQ(cfg.num_threads, 4);
    EXPECT_TRUE(cfg.local_map.map_sliding_en);
    EXPECT_TRUE(cfg.uav.imu_rate_odom);
    EXPECT_EQ(ad.path_max_poses, 2000);
    EXPECT_EQ(ad.path_stride, 1);
    EXPECT_EQ(ad.input_qos, "sensor_data");
    EXPECT_EQ(ad.input_queue_depth, 200);
    EXPECT_EQ(ad.queue_warn_size, 500);
    EXPECT_GT(cfg.camera.width, 0);
    EXPECT_GT(cfg.camera.fx, 0.0);
  }

  // Repeatable override precedence: companion_orin overridden by dev_eval
  {
    fast_livo::Config cfg;
    fast_livo_ros2::Ros2AdapterParams ad;
    fast_livo_ros2::loadConfigFromRos2Yaml(base, {orin_profile, dev_profile}, cfg, ad, "fast_livo");
    EXPECT_EQ(cfg.num_threads, 1);
    EXPECT_EQ(ad.input_qos, "reliable");
    EXPECT_EQ(ad.path_max_poses, 0);
  }

  // Bad override YAML without valid section throws
  const fs::path bad = fs::temp_directory_path() / "fast_livo_bad_override.yaml";
  {
    std::ofstream ofs(bad);
    ofs << "other_node:\n"
        << "  ros__parameters:\n"
        << "    foo: 1\n";
  }
  {
    fast_livo::Config cfg;
    fast_livo_ros2::Ros2AdapterParams ad;
    EXPECT_THROW(
        fast_livo_ros2::loadConfigFromRos2Yaml(base, {bad.string()}, cfg, ad, "fast_livo"),
        std::runtime_error);
  }
  fs::remove(bad);
}

TEST_F(Ros2ConfigTest, FramePrefixSixRulesValidation)
{
  const std::string base = configPath("avia.yaml");
  auto writeYaml = [](const fs::path &p, const std::string &body) {
    std::ofstream ofs(p);
    ofs << "/**/fast_livo:\n  ros__parameters:\n" << body;
  };

  // Valid prefixes: "", "uav1/", "fleet/uav1/" + parity between both loaders (Rule 1 & 2)
  for (const std::string &prefix : {"", "uav1/", "fleet/uav1/"})
  {
    const fs::path ov = fs::temp_directory_path() / "fast_livo_valid_prefix.yaml";
    writeYaml(ov, "    frames:\n      frame_prefix: \"" + prefix + "\"\n");

    fast_livo::Config cfg_yaml, cfg_node;
    fast_livo_ros2::Ros2AdapterParams ad_yaml, ad_node;
    fast_livo_ros2::loadConfigFromRos2Yaml(base, {ov.string()}, cfg_yaml, ad_yaml, "fast_livo");

    rclcpp::NodeOptions opts;
    opts.arguments({"--ros-args", "--params-file", base, "--params-file", ov.string()});
    auto node = std::make_shared<rclcpp::Node>("fast_livo", opts);
    fast_livo_ros2::declareAndLoadConfig(*node, cfg_node, ad_node);

    EXPECT_EQ(ad_yaml.frame_odom, prefix + "odom");
    EXPECT_EQ(ad_yaml.frame_base, prefix + "base_link");
    EXPECT_EQ(ad_yaml.frame_lidar, prefix + "lidar_link");
    EXPECT_EQ(ad_yaml.frame_camera, prefix + "camera_optical_frame");
    expectAdaptersEqual(ad_yaml, ad_node);
    fs::remove(ov);
  }

  // Invalid prefixes (Rule 2): must throw, never silently fix
  for (const std::string &bad_prefix :
       {"uav1", "/uav1/", "/uav1", "uav1//sub/", "/", "uav-1/", " uav1/"})
  {
    const fs::path ov = fs::temp_directory_path() / "fast_livo_bad_prefix.yaml";
    writeYaml(ov, "    frames:\n      frame_prefix: \"" + bad_prefix + "\"\n");
    fast_livo::Config cfg;
    fast_livo_ros2::Ros2AdapterParams ad;
    EXPECT_THROW(
        fast_livo_ros2::loadConfigFromRos2Yaml(base, {ov.string()}, cfg, ad, "fast_livo"),
        std::runtime_error)
        << "Should reject frame_prefix='" << bad_prefix << "'";
    fs::remove(ov);
  }

  // Invalid base frames (Rule 3): empty, leading '/', trailing '/', '//', already prefixed
  const std::vector<std::string> bad_base_cases = {
      "    frames:\n      odom: \"\"\n",
      "    frames:\n      odom: \"/odom\"\n",
      "    frames:\n      base: \"base_link/\"\n",
      "    frames:\n      lidar: \"a//lidar\"\n",
      "    frames:\n      frame_prefix: \"uav1/\"\n      odom: \"uav1/odom\"\n",
  };
  for (const std::string &body : bad_base_cases)
  {
    const fs::path ov = fs::temp_directory_path() / "fast_livo_bad_base_frame.yaml";
    writeYaml(ov, body);
    fast_livo::Config cfg;
    fast_livo_ros2::Ros2AdapterParams ad;
    EXPECT_THROW(
        fast_livo_ros2::loadConfigFromRos2Yaml(base, {ov.string()}, cfg, ad, "fast_livo"),
        std::runtime_error)
        << "Should reject body:\n" << body;
    fs::remove(ov);
  }
}

TEST_F(Ros2ConfigTest, PathBoundParamsValidation)
{
  const std::string base = configPath("avia.yaml");
  auto writeYaml = [](const fs::path &p, const std::string &body) {
    std::ofstream ofs(p);
    ofs << "/**/fast_livo:\n  ros__parameters:\n" << body;
  };
  const fs::path ov = fs::temp_directory_path() / "fast_livo_path_bounds.yaml";

  // Valid
  writeYaml(ov, "    publish:\n      path_max_poses: 2000\n      path_stride: 3\n");
  {
    fast_livo::Config cfg;
    fast_livo_ros2::Ros2AdapterParams ad;
    fast_livo_ros2::loadConfigFromRos2Yaml(base, {ov.string()}, cfg, ad, "fast_livo");
    EXPECT_EQ(ad.path_max_poses, 2000);
    EXPECT_EQ(ad.path_stride, 3);
  }

  // Invalid path_max_poses < 0
  writeYaml(ov, "    publish:\n      path_max_poses: -1\n");
  {
    fast_livo::Config cfg;
    fast_livo_ros2::Ros2AdapterParams ad;
    EXPECT_THROW(
        fast_livo_ros2::loadConfigFromRos2Yaml(base, {ov.string()}, cfg, ad, "fast_livo"),
        std::runtime_error);
  }

  // Invalid path_stride < 1
  writeYaml(ov, "    publish:\n      path_stride: 0\n");
  {
    fast_livo::Config cfg;
    fast_livo_ros2::Ros2AdapterParams ad;
    EXPECT_THROW(
        fast_livo_ros2::loadConfigFromRos2Yaml(base, {ov.string()}, cfg, ad, "fast_livo"),
        std::runtime_error);
  }
  fs::remove(ov);
}

TEST(MsgConversionsTest, StampRoundTripAndRollover)
{
  // Exact 1.6e9 s epoch timestamp
  const int32_t sec = 1609059060;
  const uint32_t nsec = 123456789u;
  const double t = fast_livo::stampToSec(sec, nsec);
  const auto stamp = fast_livo_ros2::secToStamp(t);
  EXPECT_EQ(stamp.sec, sec);
  EXPECT_LE(std::abs(static_cast<int64_t>(stamp.nanosec) - static_cast<int64_t>(nsec)), 1000LL);

  // Near-1.0 rollover boundary
  const auto r = fast_livo_ros2::secToStamp(10.0 + 0.9999999999);
  EXPECT_EQ(r.sec, 11);
  EXPECT_EQ(r.nanosec, 0u);
}

TEST(MsgConversionsTest, ImuAndStaticExtrinsics)
{
  sensor_msgs::msg::Imu imu_msg;
  imu_msg.header.stamp.sec = 1609059060;
  imu_msg.header.stamp.nanosec = 500000000u;
  imu_msg.linear_acceleration.x = 1.0;
  imu_msg.linear_acceleration.y = 2.0;
  imu_msg.linear_acceleration.z = 9.81;
  imu_msg.angular_velocity.x = 0.1;
  imu_msg.angular_velocity.y = -0.2;
  imu_msg.angular_velocity.z = 0.3;
  const auto s = fast_livo_ros2::toImuSample(imu_msg);
  EXPECT_DOUBLE_EQ(s.t, fast_livo::stampToSec(1609059060, 500000000u));
  EXPECT_DOUBLE_EQ(s.acc.z(), 9.81);
  EXPECT_DOUBLE_EQ(s.gyr.y(), -0.2);

  // Verify T_base_cam * T_cam_lidar == T_base_lidar using actual avia & NTU_VIRAL extrinsics
  for (const std::string &name : {"avia.yaml", "ntu_viral.yaml"})
  {
    fast_livo::Config cfg;
    fast_livo_ros2::Ros2AdapterParams ad;
    fast_livo_ros2::loadConfigFromRos2Yaml(configPath(name), cfg, ad);
    const auto ext = fast_livo_ros2::computeStaticExtrinsics(cfg.extrinsic);

    EXPECT_NEAR(ext.q_base_lidar.norm(), 1.0, 1e-12);
    EXPECT_NEAR(ext.q_base_camera.norm(), 1.0, 1e-12);

    Eigen::Isometry3d T_bl = Eigen::Isometry3d::Identity();
    T_bl.linear() = ext.q_base_lidar.toRotationMatrix();
    T_bl.translation() = ext.t_base_lidar;

    Eigen::Isometry3d T_bc = Eigen::Isometry3d::Identity();
    T_bc.linear() = ext.q_base_camera.toRotationMatrix();
    T_bc.translation() = ext.t_base_camera;

    Eigen::Isometry3d T_cl = Eigen::Isometry3d::Identity();
    T_cl.linear() = Eigen::Quaterniond(cfg.extrinsic.R_cl).normalized().toRotationMatrix();
    T_cl.translation() = cfg.extrinsic.P_cl;

    const Eigen::Isometry3d T_bl_check = T_bc * T_cl;
    EXPECT_TRUE(T_bl_check.matrix().isApprox(T_bl.matrix(), 1e-5)) << name;
  }
}

TEST(MsgConversionsTest, LivoxAndOust64Preprocess)
{
  fast_livo::PreprocessConfig pcfg;
  pcfg.lidar_type = fast_livo::LidarType::Avia;
  pcfg.blind = 0.5;
  pcfg.point_filter_num = 1;
  pcfg.scan_line = 6;
  fast_livo::Preprocess pre_livox(pcfg);

  livox_ros_driver2::msg::CustomMsg cmsg;
  cmsg.header.stamp.sec = 100;
  cmsg.header.stamp.nanosec = 1000u;
  cmsg.timebase = 100000001000ULL;
  cmsg.point_num = 10;
  for (uint32_t i = 0; i < 10; ++i)
  {
    livox_ros_driver2::msg::CustomPoint pt;
    pt.offset_time = i * 1000000u;
    pt.x = 5.0f + 0.1f * i;
    pt.y = 1.0f;
    pt.z = 0.2f;
    pt.reflectivity = 100;
    pt.tag = 0x10; // valid single return
    pt.line = static_cast<uint8_t>(i % 6);
    cmsg.points.push_back(pt);
  }
  const auto livox_scan = fast_livo_ros2::preprocessLivox(cmsg, pre_livox);
  EXPECT_DOUBLE_EQ(livox_scan.header_time, fast_livo::stampToSec(100, 1000u));
  ASSERT_NE(livox_scan.points, nullptr);
  EXPECT_GT(livox_scan.points->size(), 0u);

  // Oust64 PointCloud2
  pcfg.lidar_type = fast_livo::LidarType::Oust64;
  pcfg.scan_line = 16;
  fast_livo::Preprocess pre_oust(pcfg);
  pcl::PointCloud<ouster_ros::Point> oust_cloud;
  for (int i = 0; i < 10; ++i)
  {
    ouster_ros::Point p{};
    p.x = 4.0f + 0.1f * i;
    p.y = 0.5f;
    p.z = 0.1f;
    p.intensity = 50.0f;
    p.t = static_cast<uint32_t>(i * 100000);
    p.ring = static_cast<uint16_t>(i % 16);
    oust_cloud.push_back(p);
  }
  sensor_msgs::msg::PointCloud2 pc2_msg;
  pcl::toROSMsg(oust_cloud, pc2_msg);
  pc2_msg.header.stamp.sec = 200;
  pc2_msg.header.stamp.nanosec = 500u;
  const auto oust_scan = fast_livo_ros2::preprocessPointCloud2(pc2_msg, pre_oust);
  EXPECT_DOUBLE_EQ(oust_scan.header_time, fast_livo::stampToSec(200, 500u));
  ASSERT_NE(oust_scan.points, nullptr);
  EXPECT_GT(oust_scan.points->size(), 0u);
}

TEST(MsgConversionsTest, ImageAndCompressedImage)
{
  sensor_msgs::msg::Image img_msg;
  img_msg.header.stamp.sec = 50;
  img_msg.header.stamp.nanosec = 250u;
  img_msg.height = 4;
  img_msg.width = 4;
  img_msg.encoding = "mono8";
  img_msg.step = 4;
  img_msg.data.assign(16, 128);
  const auto img = fast_livo_ros2::toImage(img_msg);
  EXPECT_DOUBLE_EQ(img.t, fast_livo::stampToSec(50, 250u));
  EXPECT_EQ(img.bgr.rows, 4);
  EXPECT_EQ(img.bgr.cols, 4);
  EXPECT_EQ(img.bgr.type(), CV_8UC3);

  cv::Mat src(4, 4, CV_8UC3, cv::Scalar(10, 20, 30));
  sensor_msgs::msg::CompressedImage cimg_msg;
  cimg_msg.header.stamp.sec = 60;
  cimg_msg.header.stamp.nanosec = 750u;
  cimg_msg.format = "png";
  ASSERT_TRUE(cv::imencode(".png", src, cimg_msg.data));
  fast_livo::Image cimg_out;
  ASSERT_TRUE(fast_livo_ros2::toCompressedImage(cimg_msg, cimg_out));
  EXPECT_DOUBLE_EQ(cimg_out.t, fast_livo::stampToSec(60, 750u));
  EXPECT_EQ(cimg_out.bgr.rows, 4);
  EXPECT_EQ(cimg_out.bgr.cols, 4);
}

TEST(TrajectoryWriterTest, WritesPosesOnlyOnLioAndLo)
{
  const fs::path dir = fs::temp_directory_path() / "fast_livo_traj_writer_test";
  fs::remove_all(dir);
  const auto exact = dir / "traj_exact.txt";
  const auto tum9 = dir / "traj_tum9.txt";
  const auto timings = dir / "timings.csv";

  fast_livo_ros2::TrajectoryWriter w;
  ASSERT_TRUE(w.open(exact.string(), tum9.string(), timings.string()));

  fast_livo::StepResult r_lio;
  r_lio.stage = fast_livo::Stage::Lio;
  r_lio.state.t = 1.0;
  r_lio.state.p = Eigen::Vector3d(1.0, 2.0, 3.0);
  r_lio.timings.total_ms = 10.0;
  w.writeStep(r_lio);

  fast_livo::StepResult r_vio;
  r_vio.stage = fast_livo::Stage::Vio;
  r_vio.state.t = 1.05;
  r_vio.timings.total_ms = 5.0;
  w.writeStep(r_vio);

  fast_livo::StepResult r_lo;
  r_lo.stage = fast_livo::Stage::Lo;
  r_lo.state.t = 1.1;
  w.writeStep(r_lo);

  w.close();
  EXPECT_EQ(w.poseCount(), 2u);

  auto countLines = [](const fs::path &p) {
    std::ifstream ifs(p);
    std::string line;
    size_t n = 0;
    while (std::getline(ifs, line)) ++n;
    return n;
  };
  EXPECT_EQ(countLines(exact), 2u);
  EXPECT_EQ(countLines(tum9), 2u);
  EXPECT_EQ(countLines(timings), 4u); // header + LIO + VIO + LO
  fs::remove_all(dir);
}
