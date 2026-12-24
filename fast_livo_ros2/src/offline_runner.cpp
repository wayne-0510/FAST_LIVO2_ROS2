// SPDX-License-Identifier: GPL-2.0-only
#include "fast_livo/core/config.h"
#include "fast_livo/core/estimator.h"
#include "fast_livo/core/logger.h"
#include "fast_livo/core/preprocess.h"
#include "fast_livo_ros2/config_loader.hpp"
#include "fast_livo_ros2/msg_conversions.hpp"
#include "fast_livo_ros2/trajectory_writer.hpp"

#include <Eigen/Core>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/storage_filter.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <string>
#include <unordered_map>
#include <vector>

namespace fs = std::filesystem;

namespace
{

struct CliArgs
{
  std::string bag_path;
  std::string params_path;
  std::vector<std::string> override_paths;
  std::string out_dir;
  std::string node_name = "fast_livo";
  int threads = 1;
  bool threads_set = false;
  std::string lidar_topic;
  std::string imu_topic;
  std::string image_topic;
};

struct TimingStats
{
  std::vector<double> samples;

  void add(double ms) { samples.push_back(ms); }

  void print(const char *label) const
  {
    std::cout << "  " << label << ": n=" << samples.size();
    if (samples.empty())
    {
      std::cout << "\n";
      return;
    }
    std::vector<double> sorted = samples;
    std::sort(sorted.begin(), sorted.end());
    const double sum = std::accumulate(sorted.begin(), sorted.end(), 0.0);
    const double mean = sum / static_cast<double>(sorted.size());
    const size_t p95_idx = std::min<size_t>(
        sorted.size() - 1,
        static_cast<size_t>(std::ceil(0.95 * static_cast<double>(sorted.size()))) - 1);
    const double p95 = sorted[p95_idx];
    const double mx = sorted.back();
    std::cout << std::fixed << std::setprecision(3)
              << " mean=" << mean << " ms, p95=" << p95 << " ms, max=" << mx << " ms\n";
  }
};

void printUsage(const char *argv0)
{
  std::cerr << "Usage: " << argv0
            << " <bag> --params <yaml> --out <dir>"
            << " [--override <profile.yaml>]..."
            << " [--node-name fast_livo] [--threads <N>]"
            << " [--lidar-topic <topic>] [--imu-topic <topic>] [--image-topic <topic>]\n";
}

bool parseArgs(int argc, char **argv, CliArgs &args)
{
  for (int i = 1; i < argc; ++i)
  {
    const std::string key = argv[i];
    auto needValue = [&](const char *flag) -> const char * {
      if (i + 1 >= argc)
      {
        std::cerr << "Missing value for " << flag << "\n";
        return nullptr;
      }
      return argv[++i];
    };

    if (key == "--bag")
    {
      const char *v = needValue("--bag");
      if (!v) return false;
      args.bag_path = v;
    }
    else if (key == "--params")
    {
      const char *v = needValue("--params");
      if (!v) return false;
      args.params_path = v;
    }
    else if (key == "--override")
    {
      const char *v = needValue("--override");
      if (!v) return false;
      args.override_paths.emplace_back(v);
    }
    else if (key == "--out")
    {
      const char *v = needValue("--out");
      if (!v) return false;
      args.out_dir = v;
    }
    else if (key == "--node-name")
    {
      const char *v = needValue("--node-name");
      if (!v) return false;
      args.node_name = v;
    }
    else if (key == "--threads")
    {
      const char *v = needValue("--threads");
      if (!v) return false;
      args.threads = std::atoi(v);
      args.threads_set = true;
      if (args.threads < 1)
      {
        std::cerr << "Invalid --threads value: " << v << " (must be >= 1)\n";
        return false;
      }
    }
    else if (key == "--lidar-topic")
    {
      const char *v = needValue("--lidar-topic");
      if (!v) return false;
      args.lidar_topic = v;
    }
    else if (key == "--imu-topic")
    {
      const char *v = needValue("--imu-topic");
      if (!v) return false;
      args.imu_topic = v;
    }
    else if (key == "--image-topic")
    {
      const char *v = needValue("--image-topic");
      if (!v) return false;
      args.image_topic = v;
    }
    else if (key == "-h" || key == "--help")
    {
      printUsage(argv[0]);
      std::exit(0);
    }
    else if (!key.empty() && key[0] != '-' && args.bag_path.empty())
    {
      args.bag_path = key;
    }
    else
    {
      std::cerr << "Unknown argument: " << key << "\n";
      return false;
    }
  }

  if (args.bag_path.empty())
  {
    std::cerr << "Error: <bag> (or --bag) is required\n";
    return false;
  }
  if (args.params_path.empty())
  {
    std::cerr << "Error: --params is required\n";
    return false;
  }
  if (args.out_dir.empty())
  {
    std::cerr << "Error: --out is required\n";
    return false;
  }
  return true;
}

} // namespace

int main(int argc, char **argv)
{
  // Lock Eigen single-threaded + fixed cache sizes for cross-core determinism.
  Eigen::setNbThreads(1);
  Eigen::setCpuCacheSizes(32 * 1024, 256 * 1024, 2 * 1024 * 1024);

  CliArgs args;
  if (!parseArgs(argc, argv, args))
  {
    printUsage(argv[0]);
    return 1;
  }

  fast_livo::Config cfg;
  fast_livo_ros2::Ros2AdapterParams adapter;
  try
  {
    fast_livo_ros2::loadConfigFromRos2Yaml(
        args.params_path, args.override_paths, cfg, adapter, args.node_name);
  }
  catch (const std::exception &e)
  {
    std::cerr << "fast_livo_offline: failed to load params '" << args.params_path
              << "': " << e.what() << "\n";
    return 1;
  }

  // Only override num_threads when explicitly passed on CLI (otherwise inherit base/override YAML).
  if (args.threads_set)
  {
    cfg.num_threads = args.threads;
  }
  cfg.output_dir = args.out_dir;

  const std::string lidar_topic =
      args.lidar_topic.empty() ? adapter.offline_lidar_topic : args.lidar_topic;
  const std::string imu_topic =
      args.imu_topic.empty() ? adapter.offline_imu_topic : args.imu_topic;
  const std::string image_topic =
      args.image_topic.empty() ? adapter.offline_image_topic : args.image_topic;
  const std::string image_compressed_topic = image_topic + "/compressed";

  const fs::path out_dir(args.out_dir);
  fs::create_directories(out_dir);
  const fs::path exact_path = out_dir / "traj_exact.txt";
  const fs::path tum9_path = out_dir / "traj_tum9.txt";
  const fs::path timings_path = out_dir / "timings.csv";

  fast_livo_ros2::TrajectoryWriter writer;
  if (!writer.open(exact_path.string(), tum9_path.string(), timings_path.string()))
  {
    std::cerr << "fast_livo_offline: failed to open output files in '" << args.out_dir << "'\n";
    return 1;
  }

  rosbag2_cpp::Reader reader;
  try
  {
    reader.open(args.bag_path);
  }
  catch (const std::exception &e)
  {
    std::cerr << "fast_livo_offline: failed to open bag '" << args.bag_path
              << "': " << e.what() << "\n";
    return 1;
  }

  std::unordered_map<std::string, std::string> topic_types;
  for (const auto &meta : reader.get_all_topics_and_types())
  {
    topic_types[meta.name] = meta.type;
  }

  const bool need_lidar = (cfg.common.lidar_en != 0);
  const bool need_imu = (cfg.imu.imu_en);
  const bool need_img = (cfg.common.img_en != 0);

  if (need_lidar && topic_types.count(lidar_topic) == 0)
  {
    std::cerr << "fast_livo_offline: LiDAR topic not found in bag: " << lidar_topic << "\n";
    return 1;
  }
  if (need_imu && topic_types.count(imu_topic) == 0)
  {
    std::cerr << "fast_livo_offline: IMU topic not found in bag: " << imu_topic << "\n";
    return 1;
  }
  if (need_img && topic_types.count(image_topic) == 0 &&
      topic_types.count(image_compressed_topic) == 0)
  {
    std::cerr << "fast_livo_offline: image topic not found in bag: " << image_topic
              << " (or " << image_compressed_topic << ")\n";
    return 1;
  }

  rosbag2_storage::StorageFilter filter;
  filter.topics = {lidar_topic, imu_topic, image_topic, image_compressed_topic};
  reader.set_filter(filter);

  fast_livo::Preprocess pre(cfg.preprocess);
  fast_livo::Estimator est(cfg, fast_livo::makeStderrLogger(fast_livo::LogLevel::Info));

  fast_livo::OutputRequest req;
  req.scan_world = false;
  req.scan_world_rgb = false;
  req.effect_points = false;
  req.visual_submap = false;
  req.image_rgb = false;
  req.planes = false;
  req.diagnostics = false;

  rclcpp::Serialization<livox_ros_driver2::msg::CustomMsg> ser_livox;
  rclcpp::Serialization<sensor_msgs::msg::PointCloud2> ser_pc2;
  rclcpp::Serialization<sensor_msgs::msg::Imu> ser_imu;
  rclcpp::Serialization<sensor_msgs::msg::Image> ser_img;
  rclcpp::Serialization<sensor_msgs::msg::CompressedImage> ser_cimg;

  size_t n_lidar = 0;
  size_t n_imu = 0;
  size_t n_img = 0;
  size_t n_steps = 0;
  TimingStats lio_stats;
  TimingStats vio_stats;
  TimingStats total_stats;

  auto drainSteps = [&]() {
    while (auto res = est.step(req))
    {
      writer.writeStep(*res);
      if (res->stage == fast_livo::Stage::Lio || res->stage == fast_livo::Stage::Lo)
      {
        lio_stats.add(res->timings.lio_ms);
        total_stats.add(res->timings.total_ms);
        ++n_steps;
      }
      else if (res->stage == fast_livo::Stage::Vio)
      {
        vio_stats.add(res->timings.vio_ms);
        total_stats.add(res->timings.total_ms);
        ++n_steps;
      }
    }
  };

  while (reader.has_next())
  {
    const auto bag_msg = reader.read_next();
    const auto it = topic_types.find(bag_msg->topic_name);
    if (it == topic_types.end())
    {
      continue;
    }
    const std::string &topic = bag_msg->topic_name;
    const std::string &type = it->second;
    rclcpp::SerializedMessage serialized(*bag_msg->serialized_data);

    if (topic == lidar_topic && type == "livox_ros_driver2/msg/CustomMsg")
    {
      livox_ros_driver2::msg::CustomMsg msg;
      ser_livox.deserialize_message(&serialized, &msg);
      est.addLidar(fast_livo_ros2::preprocessLivox(msg, pre));
      ++n_lidar;
    }
    else if (topic == lidar_topic && type == "sensor_msgs/msg/PointCloud2")
    {
      sensor_msgs::msg::PointCloud2 msg;
      ser_pc2.deserialize_message(&serialized, &msg);
      est.addLidar(fast_livo_ros2::preprocessPointCloud2(msg, pre));
      ++n_lidar;
    }
    else if (topic == imu_topic && type == "sensor_msgs/msg/Imu")
    {
      sensor_msgs::msg::Imu msg;
      ser_imu.deserialize_message(&serialized, &msg);
      est.addImu(fast_livo_ros2::toImuSample(msg));
      ++n_imu;
    }
    else if (topic == image_topic && type == "sensor_msgs/msg/Image")
    {
      sensor_msgs::msg::Image msg;
      ser_img.deserialize_message(&serialized, &msg);
      est.addImage(fast_livo_ros2::toImage(msg));
      ++n_img;
    }
    else if ((topic == image_topic || topic == image_compressed_topic) &&
             type == "sensor_msgs/msg/CompressedImage")
    {
      sensor_msgs::msg::CompressedImage msg;
      ser_cimg.deserialize_message(&serialized, &msg);
      fast_livo::Image img;
      if (fast_livo_ros2::toCompressedImage(msg, img))
      {
        est.addImage(img);
        ++n_img;
      }
    }
    else
    {
      continue;
    }

    drainSteps();
  }

  writer.flush();
  writer.close();
  est.saveMap(cfg.output_dir);

  if (!fs::exists(exact_path) || fs::file_size(exact_path) == 0)
  {
    std::cerr << "fast_livo_offline: error: output trajectory is missing or empty: "
              << exact_path << "\n";
    return 1;
  }

  std::cout << "fast_livo_offline: done (lidar=" << n_lidar
            << " imu=" << n_imu
            << " img=" << n_img
            << " steps=" << n_steps
            << " poses=" << writer.poseCount() << ")\n";
  lio_stats.print("LIO");
  vio_stats.print("VIO");
  total_stats.print("Total");
  return 0;
}
