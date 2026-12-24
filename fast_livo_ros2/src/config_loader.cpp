// SPDX-License-Identifier: GPL-2.0-only
#include "fast_livo_ros2/config_loader.hpp"

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <yaml-cpp/yaml.h>

#include <regex>
#include <stdexcept>
#include <string>
#include <vector>

namespace fast_livo_ros2
{

namespace
{

std::vector<double> vecToStd(const Eigen::Vector3d &v)
{
  return {v.x(), v.y(), v.z()};
}

std::vector<double> matToStdRowMajor(const Eigen::Matrix3d &m)
{
  return {
      m(0, 0), m(0, 1), m(0, 2),
      m(1, 0), m(1, 1), m(1, 2),
      m(2, 0), m(2, 1), m(2, 2),
  };
}

Eigen::Vector3d stdToVec3(const std::vector<double> &v, const char *name)
{
  if (v.size() != 3)
  {
    throw std::runtime_error(std::string("Parameter '") + name +
                             "' must have length 3, got " + std::to_string(v.size()));
  }
  return Eigen::Vector3d(v[0], v[1], v[2]);
}

Eigen::Matrix3d stdToMat3RowMajor(const std::vector<double> &v, const char *name)
{
  if (v.size() != 9)
  {
    throw std::runtime_error(std::string("Parameter '") + name +
                             "' must have length 9, got " + std::to_string(v.size()));
  }
  Eigen::Matrix3d m;
  m << v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8];
  return m;
}

void validateAdapter(const Ros2AdapterParams &adapter)
{
  if (adapter.input_qos != "reliable" && adapter.input_qos != "sensor_data")
  {
    throw std::runtime_error("Invalid qos.input_qos '" + adapter.input_qos +
                             "' (expected 'reliable' or 'sensor_data')");
  }
  if (adapter.image_transport != "raw" && adapter.image_transport != "compressed")
  {
    throw std::runtime_error("Invalid image_transport '" + adapter.image_transport +
                             "' (expected 'raw' or 'compressed')");
  }
  if (adapter.input_queue_depth < 1)
  {
    throw std::runtime_error("qos.input_queue_depth must be >= 1");
  }
  if (adapter.queue_warn_size < 1)
  {
    throw std::runtime_error("qos.queue_warn_size must be >= 1");
  }
  if (adapter.path_max_poses < 0)
  {
    throw std::runtime_error("publish.path_max_poses must be >= 0");
  }
  if (adapter.path_stride < 1)
  {
    throw std::runtime_error("publish.path_stride must be >= 1");
  }
}

void validateAndApplyFramePrefix(Ros2AdapterParams &adapter)
{
  // Rule 2: frames.frame_prefix must be "" or match ^[A-Za-z0-9_]+(/[A-Za-z0-9_]+)*/$
  static const std::regex kPrefixRegex(R"(^[A-Za-z0-9_]+(/[A-Za-z0-9_]+)*/$)");
  if (!adapter.frame_prefix.empty() && !std::regex_match(adapter.frame_prefix, kPrefixRegex))
  {
    throw std::runtime_error(
        "Invalid frames.frame_prefix '" + adapter.frame_prefix +
        "' (expected '' or match ^[A-Za-z0-9_]+(/[A-Za-z0-9_]+)*/$)");
  }

  // Rule 3: base frames must be non-empty, no leading/trailing '/', no '//',
  // and must not already start with frame_prefix.
  auto checkBaseFrame = [&](const char *key, const std::string &val) {
    if (val.empty())
    {
      throw std::runtime_error(std::string("Frame '") + key + "' must not be empty");
    }
    if (val.front() == '/' || val.back() == '/' || val.find("//") != std::string::npos)
    {
      throw std::runtime_error(std::string("Frame '") + key + "' ('" + val +
                               "') must not start/end with '/' or contain '//'");
    }
    if (!adapter.frame_prefix.empty() &&
        val.compare(0, adapter.frame_prefix.size(), adapter.frame_prefix) == 0)
    {
      throw std::runtime_error(std::string("Frame '") + key + "' ('" + val +
                               "') already has frames.frame_prefix '" + adapter.frame_prefix +
                               "' (double prefix forbidden)");
    }
  };

  checkBaseFrame("frames.odom", adapter.frame_odom);
  checkBaseFrame("frames.base", adapter.frame_base);
  checkBaseFrame("frames.lidar", adapter.frame_lidar);
  checkBaseFrame("frames.camera", adapter.frame_camera);

  // Rule 1: single application point (config_loader only).
  if (!adapter.frame_prefix.empty())
  {
    adapter.frame_odom = adapter.frame_prefix + adapter.frame_odom;
    adapter.frame_base = adapter.frame_prefix + adapter.frame_base;
    adapter.frame_lidar = adapter.frame_prefix + adapter.frame_lidar;
    adapter.frame_camera = adapter.frame_prefix + adapter.frame_camera;
  }
}

YAML::Node getChild(const YAML::Node &parent, const char *key);

YAML::Node loadRosParametersSection(const std::string &path, const std::string &node_name)
{
  const YAML::Node file = YAML::LoadFile(path);
  const std::string wildcard_node = "/**/" + node_name;
  YAML::Node node_sec;
  for (const char *key : {node_name.c_str(), wildcard_node.c_str(), "/**"})
  {
    const YAML::Node cand = getChild(file, key);
    if (cand && cand.IsMap())
    {
      node_sec.reset(cand);
      break;
    }
  }
  if (!node_sec || !node_sec.IsMap())
  {
    throw std::runtime_error("YAML '" + path + "' has none of '" + node_name + "', '" +
                             wildcard_node + "', or '/**' top-level mapping");
  }
  const YAML::Node params = getChild(node_sec, "ros__parameters");
  if (!params || !params.IsMap())
  {
    throw std::runtime_error("YAML '" + path + "' is missing 'ros__parameters' mapping");
  }
  return params;
}

void mergeYamlMap(YAML::Node dst, const YAML::Node &src)
{
  if (!src || !src.IsMap())
  {
    return;
  }
  for (const auto &kv : src)
  {
    const std::string key = kv.first.as<std::string>();
    const YAML::Node &sval = kv.second;
    YAML::Node dval = dst[key];
    if (dval && dval.IsMap() && sval && sval.IsMap())
    {
      mergeYamlMap(dval, sval);
    }
    else
    {
      dst[key] = YAML::Clone(sval);
    }
  }
}

void validateCameraIfLivo(const fast_livo::Config &cfg)
{
  if (cfg.slamMode() == fast_livo::SlamMode::Livo)
  {
    if (cfg.camera.model != "Pinhole" && cfg.camera.model != "EquidistantCamera")
    {
      throw std::runtime_error("Unsupported camera.model '" + cfg.camera.model + "'");
    }
    if (cfg.camera.width <= 0 || cfg.camera.height <= 0 ||
        cfg.camera.fx <= 0.0 || cfg.camera.fy <= 0.0)
    {
      throw std::runtime_error(
          "Missing or invalid camera intrinsics (width/height/fx/fy must be > 0 in Livo mode)");
    }
  }
}

YAML::Node getChild(const YAML::Node &parent, const char *key)
{
  if (!parent || !parent.IsMap())
  {
    return YAML::Node();
  }
  return parent[key];
}

template <typename T>
T readOpt(const YAML::Node &parent, const char *key, const T &def)
{
  if (!parent || !parent.IsMap())
  {
    return def;
  }
  const YAML::Node node = parent[key];
  if (!node || node.IsNull())
  {
    return def;
  }
  return node.as<T>();
}

template <typename T>
std::vector<T> readOptVec(const YAML::Node &parent, const char *key, const std::vector<T> &def)
{
  if (!parent || !parent.IsMap())
  {
    return def;
  }
  const YAML::Node node = parent[key];
  if (!node || node.IsNull())
  {
    return def;
  }
  if (!node.IsSequence())
  {
    throw std::runtime_error(std::string("Parameter '") + key + "' must be a YAML sequence");
  }
  std::vector<T> out;
  out.reserve(node.size());
  for (const auto &el : node)
  {
    out.push_back(el.as<T>());
  }
  return out;
}

template <typename T>
T declareRO(rclcpp::Node &node,
            const std::string &name,
            const T &default_value,
            const rcl_interfaces::msg::ParameterDescriptor &desc)
{
  return node.declare_parameter<T>(name, default_value, desc);
}

} // namespace

void makeDefaultConfigAndAdapter(fast_livo::Config &cfg, Ros2AdapterParams &adapter)
{
  cfg = fast_livo::Config{};
  // Same defaults as upstream.
  cfg.common.img_en = 1;
  cfg.common.lidar_en = 1;
  cfg.common.ros_driver_bug_fix = false;

  cfg.extrinsic.T_il = Eigen::Vector3d::Zero();
  cfg.extrinsic.R_il = Eigen::Matrix3d::Identity();
  cfg.extrinsic.P_cl = Eigen::Vector3d::Zero();
  cfg.extrinsic.R_cl = Eigen::Matrix3d::Identity();

  cfg.time_offset.imu_time_offset = 0.0;
  cfg.time_offset.img_time_offset = 0.0;
  cfg.time_offset.lidar_time_offset = 0.0;
  cfg.time_offset.exposure_time_init = 0.0;

  cfg.preprocess.lidar_type = fast_livo::LidarType::Avia;
  cfg.preprocess.scan_line = 6;
  cfg.preprocess.blind = 0.01;
  cfg.preprocess.point_filter_num = 3;
  cfg.preprocess.filter_size_surf = 0.5;
  cfg.preprocess.feature_extract_enabled = false;
  cfg.preprocess.hilti_en = false;

  cfg.imu.imu_en = false;
  cfg.imu.imu_int_frame = 3;
  cfg.imu.acc_cov = 1.0;
  cfg.imu.gyr_cov = 1.0;
  cfg.imu.gravity_est_en = true;
  cfg.imu.ba_bg_est_en = true;

  cfg.uav.imu_rate_odom = false;
  cfg.uav.gravity_align_en = false;

  cfg.lio.max_iterations = 5;
  cfg.lio.dept_err = 0.05;
  cfg.lio.beam_err = 0.02;
  cfg.lio.min_eigen_value = 0.01;
  cfg.lio.voxel_size = 0.5;
  cfg.lio.max_layer = 1;
  cfg.lio.max_points_num = 50;
  cfg.lio.layer_init_num = {5, 5, 5, 5, 5};
  cfg.lio.sigma_num = 3.0;

  cfg.local_map.map_sliding_en = false;
  cfg.local_map.half_map_size = 100;
  cfg.local_map.sliding_thresh = 8.0;

  cfg.vio.max_iterations = 5;
  cfg.vio.img_point_cov = 100.0;
  cfg.vio.patch_size = 8;
  cfg.vio.patch_pyrimid_level = 3;
  cfg.vio.normal_en = true;
  cfg.vio.raycast_en = false;
  cfg.vio.inverse_composition_en = false;
  cfg.vio.exposure_estimate_en = true;
  cfg.vio.reject_points_behind_camera = false;
  cfg.vio.inv_expo_cov = 0.2;
  cfg.vio.outlier_threshold = 1000.0;
  cfg.vio.grid_size = 5;
  cfg.vio.grid_n_height = 17;

  cfg.publish.dense_map_en = false;
  cfg.publish.pub_scan_num = 1;
  cfg.publish.blind_rgb_points = 0.01;
  cfg.publish.pub_effect_point_en = false;
  cfg.publish.pub_plane_en = false;

  cfg.pcd_save.pcd_save_en = false;
  cfg.pcd_save.type = 0;
  cfg.pcd_save.interval = -1;
  cfg.pcd_save.filter_size_pcd = 0.5;
  cfg.pcd_save.colmap_output_en = false;

  cfg.image_save.img_save_en = false;
  cfg.image_save.interval = 1;

  cfg.debug.plot_time = -10.0;
  cfg.debug.frame_cnt = 6;
  cfg.debug.write_debug_files = false;

  cfg.camera.model = "Pinhole";
  cfg.camera.width = 0;
  cfg.camera.height = 0;
  cfg.camera.scale = 1.0;
  cfg.camera.fx = 0.0;
  cfg.camera.fy = 0.0;
  cfg.camera.cx = 0.0;
  cfg.camera.cy = 0.0;
  cfg.camera.distortion = {0.0, 0.0, 0.0, 0.0};

  cfg.output_dir = "";
  cfg.num_threads = 1;

  adapter = Ros2AdapterParams{};
}

void loadConfigFromRos2Yaml(const std::string &path,
                            fast_livo::Config &cfg,
                            Ros2AdapterParams &adapter,
                            const std::string &node_name)
{
  loadConfigFromRos2Yaml(path, {}, cfg, adapter, node_name);
}

void loadConfigFromRos2Yaml(const std::string &base_path,
                            const std::vector<std::string> &override_paths,
                            fast_livo::Config &cfg,
                            Ros2AdapterParams &adapter,
                            const std::string &node_name)
{
  makeDefaultConfigAndAdapter(cfg, adapter);

  YAML::Node root = YAML::Clone(loadRosParametersSection(base_path, node_name));
  for (const std::string &ov_path : override_paths)
  {
    const YAML::Node ov_root = loadRosParametersSection(ov_path, node_name);
    mergeYamlMap(root, ov_root);
  }

  const YAML::Node common = getChild(root, "common");
  cfg.common.img_en = static_cast<int>(readOpt<int64_t>(common, "img_en", cfg.common.img_en));
  cfg.common.lidar_en = static_cast<int>(readOpt<int64_t>(common, "lidar_en", cfg.common.lidar_en));
  cfg.common.ros_driver_bug_fix =
      readOpt<bool>(common, "ros_driver_bug_fix", cfg.common.ros_driver_bug_fix);

  const YAML::Node extrin = getChild(root, "extrin_calib");
  cfg.extrinsic.T_il = stdToVec3(
      readOptVec<double>(extrin, "extrinsic_T", vecToStd(cfg.extrinsic.T_il)),
      "extrin_calib.extrinsic_T");
  cfg.extrinsic.R_il = stdToMat3RowMajor(
      readOptVec<double>(extrin, "extrinsic_R", matToStdRowMajor(cfg.extrinsic.R_il)),
      "extrin_calib.extrinsic_R");
  cfg.extrinsic.P_cl = stdToVec3(
      readOptVec<double>(extrin, "Pcl", vecToStd(cfg.extrinsic.P_cl)),
      "extrin_calib.Pcl");
  cfg.extrinsic.R_cl = stdToMat3RowMajor(
      readOptVec<double>(extrin, "Rcl", matToStdRowMajor(cfg.extrinsic.R_cl)),
      "extrin_calib.Rcl");

  const YAML::Node toff = getChild(root, "time_offset");
  cfg.time_offset.imu_time_offset =
      readOpt<double>(toff, "imu_time_offset", cfg.time_offset.imu_time_offset);
  cfg.time_offset.img_time_offset =
      readOpt<double>(toff, "img_time_offset", cfg.time_offset.img_time_offset);
  cfg.time_offset.lidar_time_offset =
      readOpt<double>(toff, "lidar_time_offset", cfg.time_offset.lidar_time_offset);
  cfg.time_offset.exposure_time_init =
      readOpt<double>(toff, "exposure_time_init", cfg.time_offset.exposure_time_init);

  const YAML::Node pre = getChild(root, "preprocess");
  cfg.preprocess.lidar_type = static_cast<fast_livo::LidarType>(
      readOpt<int64_t>(pre, "lidar_type", static_cast<int64_t>(cfg.preprocess.lidar_type)));
  cfg.preprocess.scan_line = static_cast<int>(
      readOpt<int64_t>(pre, "scan_line", cfg.preprocess.scan_line));
  cfg.preprocess.blind = readOpt<double>(pre, "blind", cfg.preprocess.blind);
  cfg.preprocess.point_filter_num = static_cast<int>(
      readOpt<int64_t>(pre, "point_filter_num", cfg.preprocess.point_filter_num));
  cfg.preprocess.filter_size_surf =
      readOpt<double>(pre, "filter_size_surf", cfg.preprocess.filter_size_surf);
  cfg.preprocess.feature_extract_enabled =
      readOpt<bool>(pre, "feature_extract_enabled", cfg.preprocess.feature_extract_enabled);
  cfg.preprocess.hilti_en = readOpt<bool>(pre, "hilti_en", cfg.preprocess.hilti_en);

  const YAML::Node imu = getChild(root, "imu");
  cfg.imu.imu_en = readOpt<bool>(imu, "imu_en", cfg.imu.imu_en);
  cfg.imu.imu_int_frame = static_cast<int>(
      readOpt<int64_t>(imu, "imu_int_frame", cfg.imu.imu_int_frame));
  cfg.imu.acc_cov = readOpt<double>(imu, "acc_cov", cfg.imu.acc_cov);
  cfg.imu.gyr_cov = readOpt<double>(imu, "gyr_cov", cfg.imu.gyr_cov);
  cfg.imu.gravity_est_en = readOpt<bool>(imu, "gravity_est_en", cfg.imu.gravity_est_en);
  cfg.imu.ba_bg_est_en = readOpt<bool>(imu, "ba_bg_est_en", cfg.imu.ba_bg_est_en);

  const YAML::Node uav = getChild(root, "uav");
  cfg.uav.imu_rate_odom = readOpt<bool>(uav, "imu_rate_odom", cfg.uav.imu_rate_odom);
  cfg.uav.gravity_align_en = readOpt<bool>(uav, "gravity_align_en", cfg.uav.gravity_align_en);

  const YAML::Node lio = getChild(root, "lio");
  cfg.lio.max_iterations = static_cast<int>(
      readOpt<int64_t>(lio, "max_iterations", cfg.lio.max_iterations));
  cfg.lio.dept_err = readOpt<double>(lio, "dept_err", cfg.lio.dept_err);
  cfg.lio.beam_err = readOpt<double>(lio, "beam_err", cfg.lio.beam_err);
  cfg.lio.min_eigen_value = readOpt<double>(lio, "min_eigen_value", cfg.lio.min_eigen_value);
  cfg.lio.voxel_size = readOpt<double>(lio, "voxel_size", cfg.lio.voxel_size);
  cfg.lio.max_layer = static_cast<int>(readOpt<int64_t>(lio, "max_layer", cfg.lio.max_layer));
  cfg.lio.max_points_num = static_cast<int>(
      readOpt<int64_t>(lio, "max_points_num", cfg.lio.max_points_num));
  {
    std::vector<int64_t> def64(cfg.lio.layer_init_num.begin(), cfg.lio.layer_init_num.end());
    auto vals64 = readOptVec<int64_t>(lio, "layer_init_num", def64);
    cfg.lio.layer_init_num.assign(vals64.begin(), vals64.end());
  }
  cfg.lio.sigma_num = readOpt<double>(lio, "sigma_num", cfg.lio.sigma_num);

  const YAML::Node lmap = getChild(root, "local_map");
  cfg.local_map.map_sliding_en = readOpt<bool>(lmap, "map_sliding_en", cfg.local_map.map_sliding_en);
  cfg.local_map.half_map_size = static_cast<int>(
      readOpt<int64_t>(lmap, "half_map_size", cfg.local_map.half_map_size));
  cfg.local_map.sliding_thresh = readOpt<double>(lmap, "sliding_thresh", cfg.local_map.sliding_thresh);

  const YAML::Node vio = getChild(root, "vio");
  cfg.vio.max_iterations = static_cast<int>(
      readOpt<int64_t>(vio, "max_iterations", cfg.vio.max_iterations));
  cfg.vio.img_point_cov = readOpt<double>(vio, "img_point_cov", cfg.vio.img_point_cov);
  cfg.vio.patch_size = static_cast<int>(readOpt<int64_t>(vio, "patch_size", cfg.vio.patch_size));
  cfg.vio.patch_pyrimid_level = static_cast<int>(
      readOpt<int64_t>(vio, "patch_pyrimid_level", cfg.vio.patch_pyrimid_level));
  cfg.vio.normal_en = readOpt<bool>(vio, "normal_en", cfg.vio.normal_en);
  cfg.vio.raycast_en = readOpt<bool>(vio, "raycast_en", cfg.vio.raycast_en);
  cfg.vio.inverse_composition_en =
      readOpt<bool>(vio, "inverse_composition_en", cfg.vio.inverse_composition_en);
  cfg.vio.exposure_estimate_en =
      readOpt<bool>(vio, "exposure_estimate_en", cfg.vio.exposure_estimate_en);
  cfg.vio.reject_points_behind_camera =
      readOpt<bool>(vio, "reject_points_behind_camera", cfg.vio.reject_points_behind_camera);
  cfg.vio.inv_expo_cov = readOpt<double>(vio, "inv_expo_cov", cfg.vio.inv_expo_cov);
  cfg.vio.outlier_threshold = readOpt<double>(vio, "outlier_threshold", cfg.vio.outlier_threshold);
  cfg.vio.grid_size = static_cast<int>(readOpt<int64_t>(vio, "grid_size", cfg.vio.grid_size));
  cfg.vio.grid_n_height = static_cast<int>(
      readOpt<int64_t>(vio, "grid_n_height", cfg.vio.grid_n_height));

  const YAML::Node pub = getChild(root, "publish");
  cfg.publish.dense_map_en = readOpt<bool>(pub, "dense_map_en", cfg.publish.dense_map_en);
  cfg.publish.pub_scan_num = static_cast<int>(
      readOpt<int64_t>(pub, "pub_scan_num", cfg.publish.pub_scan_num));
  cfg.publish.blind_rgb_points =
      readOpt<double>(pub, "blind_rgb_points", cfg.publish.blind_rgb_points);
  cfg.publish.pub_effect_point_en =
      readOpt<bool>(pub, "pub_effect_point_en", cfg.publish.pub_effect_point_en);
  cfg.publish.pub_plane_en = readOpt<bool>(pub, "pub_plane_en", cfg.publish.pub_plane_en);
  adapter.path_max_poses = static_cast<int>(
      readOpt<int64_t>(pub, "path_max_poses", adapter.path_max_poses));
  adapter.path_stride = static_cast<int>(
      readOpt<int64_t>(pub, "path_stride", adapter.path_stride));

  const YAML::Node pcd = getChild(root, "pcd_save");
  cfg.pcd_save.pcd_save_en = readOpt<bool>(pcd, "pcd_save_en", cfg.pcd_save.pcd_save_en);
  cfg.pcd_save.type = static_cast<int>(readOpt<int64_t>(pcd, "type", cfg.pcd_save.type));
  cfg.pcd_save.interval = static_cast<int>(readOpt<int64_t>(pcd, "interval", cfg.pcd_save.interval));
  cfg.pcd_save.filter_size_pcd =
      readOpt<double>(pcd, "filter_size_pcd", cfg.pcd_save.filter_size_pcd);
  cfg.pcd_save.colmap_output_en =
      readOpt<bool>(pcd, "colmap_output_en", cfg.pcd_save.colmap_output_en);

  const YAML::Node isave = getChild(root, "image_save");
  cfg.image_save.img_save_en = readOpt<bool>(isave, "img_save_en", cfg.image_save.img_save_en);
  cfg.image_save.interval = static_cast<int>(
      readOpt<int64_t>(isave, "interval", cfg.image_save.interval));

  const YAML::Node dbg = getChild(root, "debug");
  cfg.debug.plot_time = readOpt<double>(dbg, "plot_time", cfg.debug.plot_time);
  cfg.debug.frame_cnt = static_cast<int>(readOpt<int64_t>(dbg, "frame_cnt", cfg.debug.frame_cnt));
  cfg.debug.write_debug_files = readOpt<bool>(dbg, "write_debug_files", cfg.debug.write_debug_files);

  const YAML::Node cam = getChild(root, "camera");
  cfg.camera.model = readOpt<std::string>(cam, "model", cfg.camera.model);
  cfg.camera.width = static_cast<int>(readOpt<int64_t>(cam, "width", cfg.camera.width));
  cfg.camera.height = static_cast<int>(readOpt<int64_t>(cam, "height", cfg.camera.height));
  cfg.camera.scale = readOpt<double>(cam, "scale", cfg.camera.scale);
  cfg.camera.fx = readOpt<double>(cam, "fx", cfg.camera.fx);
  cfg.camera.fy = readOpt<double>(cam, "fy", cfg.camera.fy);
  cfg.camera.cx = readOpt<double>(cam, "cx", cfg.camera.cx);
  cfg.camera.cy = readOpt<double>(cam, "cy", cfg.camera.cy);
  cfg.camera.distortion = readOptVec<double>(cam, "distortion", cfg.camera.distortion);

  cfg.num_threads = static_cast<int>(readOpt<int64_t>(root, "num_threads", cfg.num_threads));
  cfg.output_dir = readOpt<std::string>(root, "output_dir", cfg.output_dir);

  const YAML::Node frames = getChild(root, "frames");
  adapter.frame_prefix = readOpt<std::string>(frames, "frame_prefix", adapter.frame_prefix);
  adapter.frame_odom = readOpt<std::string>(frames, "odom", adapter.frame_odom);
  adapter.frame_base = readOpt<std::string>(frames, "base", adapter.frame_base);
  adapter.frame_lidar = readOpt<std::string>(frames, "lidar", adapter.frame_lidar);
  adapter.frame_camera = readOpt<std::string>(frames, "camera", adapter.frame_camera);

  const YAML::Node qos = getChild(root, "qos");
  adapter.input_qos = readOpt<std::string>(qos, "input_qos", adapter.input_qos);
  adapter.input_queue_depth = static_cast<int>(
      readOpt<int64_t>(qos, "input_queue_depth", adapter.input_queue_depth));
  adapter.queue_warn_size = static_cast<int>(
      readOpt<int64_t>(qos, "queue_warn_size", adapter.queue_warn_size));

  adapter.image_transport = readOpt<std::string>(root, "image_transport", adapter.image_transport);

  const YAML::Node offline = getChild(root, "offline");
  adapter.offline_lidar_topic =
      readOpt<std::string>(offline, "lidar_topic", adapter.offline_lidar_topic);
  adapter.offline_imu_topic =
      readOpt<std::string>(offline, "imu_topic", adapter.offline_imu_topic);
  adapter.offline_image_topic =
      readOpt<std::string>(offline, "image_topic", adapter.offline_image_topic);

  const YAML::Node eval = getChild(root, "eval");
  adapter.eval_trajectory_output_path =
      readOpt<std::string>(eval, "trajectory_output_path", adapter.eval_trajectory_output_path);
  adapter.eval_exact_trajectory_output_path = readOpt<std::string>(
      eval, "exact_trajectory_output_path", adapter.eval_exact_trajectory_output_path);
  adapter.eval_timings_output_path =
      readOpt<std::string>(eval, "timings_output_path", adapter.eval_timings_output_path);

  validateCameraIfLivo(cfg);
  validateAdapter(adapter);
  validateAndApplyFramePrefix(adapter);
}

void declareAndLoadConfig(rclcpp::Node &node,
                          fast_livo::Config &cfg,
                          Ros2AdapterParams &adapter)
{
  makeDefaultConfigAndAdapter(cfg, adapter);

  rcl_interfaces::msg::ParameterDescriptor ro;
  ro.read_only = true;

  cfg.common.img_en = static_cast<int>(
      declareRO<int64_t>(node, "common.img_en", cfg.common.img_en, ro));
  cfg.common.lidar_en = static_cast<int>(
      declareRO<int64_t>(node, "common.lidar_en", cfg.common.lidar_en, ro));
  cfg.common.ros_driver_bug_fix =
      declareRO<bool>(node, "common.ros_driver_bug_fix", cfg.common.ros_driver_bug_fix, ro);

  cfg.extrinsic.T_il = stdToVec3(
      declareRO<std::vector<double>>(node, "extrin_calib.extrinsic_T",
                                     vecToStd(cfg.extrinsic.T_il), ro),
      "extrin_calib.extrinsic_T");
  cfg.extrinsic.R_il = stdToMat3RowMajor(
      declareRO<std::vector<double>>(node, "extrin_calib.extrinsic_R",
                                     matToStdRowMajor(cfg.extrinsic.R_il), ro),
      "extrin_calib.extrinsic_R");
  cfg.extrinsic.P_cl = stdToVec3(
      declareRO<std::vector<double>>(node, "extrin_calib.Pcl",
                                     vecToStd(cfg.extrinsic.P_cl), ro),
      "extrin_calib.Pcl");
  cfg.extrinsic.R_cl = stdToMat3RowMajor(
      declareRO<std::vector<double>>(node, "extrin_calib.Rcl",
                                     matToStdRowMajor(cfg.extrinsic.R_cl), ro),
      "extrin_calib.Rcl");

  cfg.time_offset.imu_time_offset =
      declareRO<double>(node, "time_offset.imu_time_offset", cfg.time_offset.imu_time_offset, ro);
  cfg.time_offset.img_time_offset =
      declareRO<double>(node, "time_offset.img_time_offset", cfg.time_offset.img_time_offset, ro);
  cfg.time_offset.lidar_time_offset =
      declareRO<double>(node, "time_offset.lidar_time_offset", cfg.time_offset.lidar_time_offset, ro);
  cfg.time_offset.exposure_time_init =
      declareRO<double>(node, "time_offset.exposure_time_init", cfg.time_offset.exposure_time_init, ro);

  cfg.preprocess.lidar_type = static_cast<fast_livo::LidarType>(
      declareRO<int64_t>(node, "preprocess.lidar_type",
                         static_cast<int64_t>(cfg.preprocess.lidar_type), ro));
  cfg.preprocess.scan_line = static_cast<int>(
      declareRO<int64_t>(node, "preprocess.scan_line", cfg.preprocess.scan_line, ro));
  cfg.preprocess.blind =
      declareRO<double>(node, "preprocess.blind", cfg.preprocess.blind, ro);
  cfg.preprocess.point_filter_num = static_cast<int>(
      declareRO<int64_t>(node, "preprocess.point_filter_num", cfg.preprocess.point_filter_num, ro));
  cfg.preprocess.filter_size_surf =
      declareRO<double>(node, "preprocess.filter_size_surf", cfg.preprocess.filter_size_surf, ro);
  cfg.preprocess.feature_extract_enabled =
      declareRO<bool>(node, "preprocess.feature_extract_enabled",
                      cfg.preprocess.feature_extract_enabled, ro);
  cfg.preprocess.hilti_en =
      declareRO<bool>(node, "preprocess.hilti_en", cfg.preprocess.hilti_en, ro);

  cfg.imu.imu_en = declareRO<bool>(node, "imu.imu_en", cfg.imu.imu_en, ro);
  cfg.imu.imu_int_frame = static_cast<int>(
      declareRO<int64_t>(node, "imu.imu_int_frame", cfg.imu.imu_int_frame, ro));
  cfg.imu.acc_cov = declareRO<double>(node, "imu.acc_cov", cfg.imu.acc_cov, ro);
  cfg.imu.gyr_cov = declareRO<double>(node, "imu.gyr_cov", cfg.imu.gyr_cov, ro);
  cfg.imu.gravity_est_en =
      declareRO<bool>(node, "imu.gravity_est_en", cfg.imu.gravity_est_en, ro);
  cfg.imu.ba_bg_est_en = declareRO<bool>(node, "imu.ba_bg_est_en", cfg.imu.ba_bg_est_en, ro);

  cfg.uav.imu_rate_odom = declareRO<bool>(node, "uav.imu_rate_odom", cfg.uav.imu_rate_odom, ro);
  cfg.uav.gravity_align_en =
      declareRO<bool>(node, "uav.gravity_align_en", cfg.uav.gravity_align_en, ro);

  cfg.lio.max_iterations = static_cast<int>(
      declareRO<int64_t>(node, "lio.max_iterations", cfg.lio.max_iterations, ro));
  cfg.lio.dept_err = declareRO<double>(node, "lio.dept_err", cfg.lio.dept_err, ro);
  cfg.lio.beam_err = declareRO<double>(node, "lio.beam_err", cfg.lio.beam_err, ro);
  cfg.lio.min_eigen_value =
      declareRO<double>(node, "lio.min_eigen_value", cfg.lio.min_eigen_value, ro);
  cfg.lio.voxel_size = declareRO<double>(node, "lio.voxel_size", cfg.lio.voxel_size, ro);
  cfg.lio.max_layer = static_cast<int>(
      declareRO<int64_t>(node, "lio.max_layer", cfg.lio.max_layer, ro));
  cfg.lio.max_points_num = static_cast<int>(
      declareRO<int64_t>(node, "lio.max_points_num", cfg.lio.max_points_num, ro));
  {
    std::vector<int64_t> def64(cfg.lio.layer_init_num.begin(), cfg.lio.layer_init_num.end());
    auto vals64 = declareRO<std::vector<int64_t>>(node, "lio.layer_init_num", def64, ro);
    cfg.lio.layer_init_num.assign(vals64.begin(), vals64.end());
  }
  cfg.lio.sigma_num = declareRO<double>(node, "lio.sigma_num", cfg.lio.sigma_num, ro);

  cfg.local_map.map_sliding_en =
      declareRO<bool>(node, "local_map.map_sliding_en", cfg.local_map.map_sliding_en, ro);
  cfg.local_map.half_map_size = static_cast<int>(
      declareRO<int64_t>(node, "local_map.half_map_size", cfg.local_map.half_map_size, ro));
  cfg.local_map.sliding_thresh =
      declareRO<double>(node, "local_map.sliding_thresh", cfg.local_map.sliding_thresh, ro);

  cfg.vio.max_iterations = static_cast<int>(
      declareRO<int64_t>(node, "vio.max_iterations", cfg.vio.max_iterations, ro));
  cfg.vio.img_point_cov =
      declareRO<double>(node, "vio.img_point_cov", cfg.vio.img_point_cov, ro);
  cfg.vio.patch_size = static_cast<int>(
      declareRO<int64_t>(node, "vio.patch_size", cfg.vio.patch_size, ro));
  cfg.vio.patch_pyrimid_level = static_cast<int>(
      declareRO<int64_t>(node, "vio.patch_pyrimid_level", cfg.vio.patch_pyrimid_level, ro));
  cfg.vio.normal_en = declareRO<bool>(node, "vio.normal_en", cfg.vio.normal_en, ro);
  cfg.vio.raycast_en = declareRO<bool>(node, "vio.raycast_en", cfg.vio.raycast_en, ro);
  cfg.vio.inverse_composition_en =
      declareRO<bool>(node, "vio.inverse_composition_en", cfg.vio.inverse_composition_en, ro);
  cfg.vio.exposure_estimate_en =
      declareRO<bool>(node, "vio.exposure_estimate_en", cfg.vio.exposure_estimate_en, ro);
  cfg.vio.reject_points_behind_camera = declareRO<bool>(
      node, "vio.reject_points_behind_camera", cfg.vio.reject_points_behind_camera, ro);
  cfg.vio.inv_expo_cov = declareRO<double>(node, "vio.inv_expo_cov", cfg.vio.inv_expo_cov, ro);
  cfg.vio.outlier_threshold =
      declareRO<double>(node, "vio.outlier_threshold", cfg.vio.outlier_threshold, ro);
  cfg.vio.grid_size = static_cast<int>(
      declareRO<int64_t>(node, "vio.grid_size", cfg.vio.grid_size, ro));
  cfg.vio.grid_n_height = static_cast<int>(
      declareRO<int64_t>(node, "vio.grid_n_height", cfg.vio.grid_n_height, ro));

  cfg.publish.dense_map_en =
      declareRO<bool>(node, "publish.dense_map_en", cfg.publish.dense_map_en, ro);
  cfg.publish.pub_scan_num = static_cast<int>(
      declareRO<int64_t>(node, "publish.pub_scan_num", cfg.publish.pub_scan_num, ro));
  cfg.publish.blind_rgb_points =
      declareRO<double>(node, "publish.blind_rgb_points", cfg.publish.blind_rgb_points, ro);
  cfg.publish.pub_effect_point_en =
      declareRO<bool>(node, "publish.pub_effect_point_en", cfg.publish.pub_effect_point_en, ro);
  cfg.publish.pub_plane_en =
      declareRO<bool>(node, "publish.pub_plane_en", cfg.publish.pub_plane_en, ro);
  adapter.path_max_poses = static_cast<int>(
      declareRO<int64_t>(node, "publish.path_max_poses", adapter.path_max_poses, ro));
  adapter.path_stride = static_cast<int>(
      declareRO<int64_t>(node, "publish.path_stride", adapter.path_stride, ro));

  cfg.pcd_save.pcd_save_en =
      declareRO<bool>(node, "pcd_save.pcd_save_en", cfg.pcd_save.pcd_save_en, ro);
  cfg.pcd_save.type = static_cast<int>(
      declareRO<int64_t>(node, "pcd_save.type", cfg.pcd_save.type, ro));
  cfg.pcd_save.interval = static_cast<int>(
      declareRO<int64_t>(node, "pcd_save.interval", cfg.pcd_save.interval, ro));
  cfg.pcd_save.filter_size_pcd =
      declareRO<double>(node, "pcd_save.filter_size_pcd", cfg.pcd_save.filter_size_pcd, ro);
  cfg.pcd_save.colmap_output_en =
      declareRO<bool>(node, "pcd_save.colmap_output_en", cfg.pcd_save.colmap_output_en, ro);

  cfg.image_save.img_save_en =
      declareRO<bool>(node, "image_save.img_save_en", cfg.image_save.img_save_en, ro);
  cfg.image_save.interval = static_cast<int>(
      declareRO<int64_t>(node, "image_save.interval", cfg.image_save.interval, ro));

  cfg.debug.plot_time = declareRO<double>(node, "debug.plot_time", cfg.debug.plot_time, ro);
  cfg.debug.frame_cnt = static_cast<int>(
      declareRO<int64_t>(node, "debug.frame_cnt", cfg.debug.frame_cnt, ro));
  cfg.debug.write_debug_files =
      declareRO<bool>(node, "debug.write_debug_files", cfg.debug.write_debug_files, ro);

  cfg.camera.model = declareRO<std::string>(node, "camera.model", cfg.camera.model, ro);
  cfg.camera.width = static_cast<int>(
      declareRO<int64_t>(node, "camera.width", cfg.camera.width, ro));
  cfg.camera.height = static_cast<int>(
      declareRO<int64_t>(node, "camera.height", cfg.camera.height, ro));
  cfg.camera.scale = declareRO<double>(node, "camera.scale", cfg.camera.scale, ro);
  cfg.camera.fx = declareRO<double>(node, "camera.fx", cfg.camera.fx, ro);
  cfg.camera.fy = declareRO<double>(node, "camera.fy", cfg.camera.fy, ro);
  cfg.camera.cx = declareRO<double>(node, "camera.cx", cfg.camera.cx, ro);
  cfg.camera.cy = declareRO<double>(node, "camera.cy", cfg.camera.cy, ro);
  cfg.camera.distortion = declareRO<std::vector<double>>(
      node, "camera.distortion", cfg.camera.distortion, ro);

  cfg.num_threads = static_cast<int>(
      declareRO<int64_t>(node, "num_threads", cfg.num_threads, ro));
  cfg.output_dir = declareRO<std::string>(node, "output_dir", cfg.output_dir, ro);

  adapter.frame_prefix =
      declareRO<std::string>(node, "frames.frame_prefix", adapter.frame_prefix, ro);
  adapter.frame_odom = declareRO<std::string>(node, "frames.odom", adapter.frame_odom, ro);
  adapter.frame_base = declareRO<std::string>(node, "frames.base", adapter.frame_base, ro);
  adapter.frame_lidar = declareRO<std::string>(node, "frames.lidar", adapter.frame_lidar, ro);
  adapter.frame_camera = declareRO<std::string>(node, "frames.camera", adapter.frame_camera, ro);

  adapter.input_qos = declareRO<std::string>(node, "qos.input_qos", adapter.input_qos, ro);
  adapter.input_queue_depth = static_cast<int>(
      declareRO<int64_t>(node, "qos.input_queue_depth", adapter.input_queue_depth, ro));
  adapter.queue_warn_size = static_cast<int>(
      declareRO<int64_t>(node, "qos.queue_warn_size", adapter.queue_warn_size, ro));

  adapter.image_transport =
      declareRO<std::string>(node, "image_transport", adapter.image_transport, ro);

  adapter.offline_lidar_topic =
      declareRO<std::string>(node, "offline.lidar_topic", adapter.offline_lidar_topic, ro);
  adapter.offline_imu_topic =
      declareRO<std::string>(node, "offline.imu_topic", adapter.offline_imu_topic, ro);
  adapter.offline_image_topic =
      declareRO<std::string>(node, "offline.image_topic", adapter.offline_image_topic, ro);

  adapter.eval_trajectory_output_path = declareRO<std::string>(
      node, "eval.trajectory_output_path", adapter.eval_trajectory_output_path, ro);
  adapter.eval_exact_trajectory_output_path = declareRO<std::string>(
      node, "eval.exact_trajectory_output_path", adapter.eval_exact_trajectory_output_path, ro);
  adapter.eval_timings_output_path = declareRO<std::string>(
      node, "eval.timings_output_path", adapter.eval_timings_output_path, ro);

  validateCameraIfLivo(cfg);
  validateAdapter(adapter);
  validateAndApplyFramePrefix(adapter);
}

} // namespace fast_livo_ros2
