// SPDX-License-Identifier: GPL-2.0-only
#include "fast_livo_ros2/livo_node.hpp"
#include "fast_livo_ros2/msg_conversions.hpp"

#include <gtest/gtest.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <opencv2/imgcodecs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using namespace std::chrono_literals;

namespace
{

std::string aviaYamlPath()
{
  return ament_index_cpp::get_package_share_directory("fast_livo_ros2") + "/config/avia.yaml";
}

// Rewrite top-level `fast_livo:` to `/**:` so ROS 2 applies parameters under arbitrary namespaces.
std::string makeWildcardAviaYaml(const std::string &tag)
{
  const auto dst = std::filesystem::temp_directory_path() / ("fast_livo_wildcard_" + tag + ".yaml");
  std::ifstream in(aviaYamlPath());
  std::ofstream out(dst);
  std::string line;
  bool replaced = false;
  while (std::getline(in, line))
  {
    if (!replaced && line == "fast_livo:")
    {
      out << "/**:\n";
      replaced = true;
    }
    else
    {
      out << line << '\n';
    }
  }
  return dst.string();
}

rclcpp::NodeOptions makeOptionsWithParams(const std::string &yaml_path,
                                          const std::vector<rclcpp::Parameter> &overrides = {},
                                          const std::vector<std::string> &args = {})
{
  rclcpp::NodeOptions opts;
  opts.use_intra_process_comms(false);
  std::vector<std::string> all_args = {
      "--ros-args",
      "--params-file",
      yaml_path,
  };
  all_args.insert(all_args.end(), args.begin(), args.end());
  opts.arguments(all_args);
  opts.parameter_overrides(overrides);
  return opts;
}

class Ros2EnvTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (!rclcpp::ok())
    {
      rclcpp::init(0, nullptr);
    }
  }
};

} // namespace

TEST_F(Ros2EnvTest, InstantiateAndImageTransportRawAndCompressedWithRemapAndNamespace)
{
  // avia.yaml uses top-level `/**/fast_livo:` so it applies under arbitrary namespaces directly.
  const std::string yaml = aviaYamlPath();

  // 1. Raw transport with namespace + remap
  {
    auto opts = makeOptionsWithParams(
        yaml,
        {rclcpp::Parameter("image_transport", std::string("raw"))},
        {"-r", "__ns:=/uav1", "-r", "~/input/image:=/left_camera/image"});
    auto node = std::make_shared<fast_livo_ros2::LivoNode>(opts);
    EXPECT_STREQ(node->get_namespace(), "/uav1");
    EXPECT_EQ(node->imageSubscriptionTopic(), "/left_camera/image");
    std::vector<rclcpp::TopicEndpointInfo> info;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
    while (std::chrono::steady_clock::now() < deadline)
    {
      info = node->get_subscriptions_info_by_topic("/left_camera/image");
      if (info.size() == 1u)
      {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_EQ(info.size(), 1u);
  }

  // 2. Compressed transport with namespace + remap
  {
    auto opts = makeOptionsWithParams(
        yaml,
        {rclcpp::Parameter("image_transport", std::string("compressed"))},
        {"-r", "__ns:=/uav2", "-r", "~/input/image:=/cam/image_raw"});
    auto node = std::make_shared<fast_livo_ros2::LivoNode>(opts);
    EXPECT_STREQ(node->get_namespace(), "/uav2");
    EXPECT_EQ(node->imageSubscriptionTopic(), "/cam/image_raw/compressed");
    std::vector<rclcpp::TopicEndpointInfo> info;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
    while (std::chrono::steady_clock::now() < deadline)
    {
      info = node->get_subscriptions_info_by_topic("/cam/image_raw/compressed");
      if (info.size() == 1u)
      {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_EQ(info.size(), 1u);
  }

  // 3. Default (no remap) with namespace
  {
    auto opts = makeOptionsWithParams(
        yaml,
        {rclcpp::Parameter("image_transport", std::string("raw"))},
        {"-r", "__ns:=/robot"});
    auto node = std::make_shared<fast_livo_ros2::LivoNode>(opts);
    EXPECT_EQ(node->imageSubscriptionTopic(), "/robot/fast_livo/input/image");
  }
}

TEST_F(Ros2EnvTest, ReadOnlyParametersRejectRuntimeModification)
{
  auto opts = makeOptionsWithParams(aviaYamlPath());
  auto node = std::make_shared<fast_livo_ros2::LivoNode>(opts);

  const auto res_int = node->set_parameter(rclcpp::Parameter("local_map.half_map_size", 50));
  EXPECT_FALSE(res_int.successful);

  const auto res_bool = node->set_parameter(rclcpp::Parameter("uav.imu_rate_odom", true));
  EXPECT_FALSE(res_bool.successful);

  const auto res_qos = node->set_parameter(rclcpp::Parameter("qos.input_qos", std::string("sensor_data")));
  EXPECT_FALSE(res_qos.successful);
}

TEST_F(Ros2EnvTest, StaticTfPublishedAndQueryable)
{
  auto opts = makeOptionsWithParams(aviaYamlPath());
  auto node = std::make_shared<fast_livo_ros2::LivoNode>(opts);
  auto listener_node = std::make_shared<rclcpp::Node>("tf_test_listener");

  tf2_ros::Buffer buffer(listener_node->get_clock());
  tf2_ros::TransformListener listener(buffer);

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(listener_node);

  bool got_lidar = false;
  bool got_cam = false;
  const auto deadline = std::chrono::steady_clock::now() + 3s;
  while (std::chrono::steady_clock::now() < deadline && (!got_lidar || !got_cam))
  {
    exec.spin_some(20ms);
    if (!got_lidar && buffer.canTransform("base_link", "lidar_link", tf2::TimePointZero))
    {
      got_lidar = true;
    }
    if (!got_cam && buffer.canTransform("base_link", "camera_optical_frame", tf2::TimePointZero))
    {
      got_cam = true;
    }
  }

  ASSERT_TRUE(got_lidar) << "Timed out waiting for static TF base_link -> lidar_link";
  ASSERT_TRUE(got_cam) << "Timed out waiting for static TF base_link -> camera_optical_frame";

  const auto tf_lidar = buffer.lookupTransform("base_link", "lidar_link", tf2::TimePointZero);
  const auto tf_cam = buffer.lookupTransform("base_link", "camera_optical_frame", tf2::TimePointZero);
  EXPECT_TRUE(std::isfinite(tf_lidar.transform.translation.x));
  EXPECT_TRUE(std::isfinite(tf_cam.transform.rotation.w));
}

TEST_F(Ros2EnvTest, DeferredSaveMapCompletesWithoutBlockingSingleThreadedExecutor)
{
  const auto tmp_dir = std::filesystem::temp_directory_path() / "fast_livo_smoke_save_map";
  std::filesystem::remove_all(tmp_dir);
  std::filesystem::create_directories(tmp_dir);

  auto opts = makeOptionsWithParams(
      aviaYamlPath(),
      {rclcpp::Parameter("output_dir", tmp_dir.string())});
  auto node = std::make_shared<fast_livo_ros2::LivoNode>(opts);
  auto client_node = std::make_shared<rclcpp::Node>("save_map_test_client");
  auto client = client_node->create_client<std_srvs::srv::Trigger>("/fast_livo/save_map");

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(client_node);

  ASSERT_TRUE(client->wait_for_service(3s));
  auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
  auto future = client->async_send_request(req);

  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (std::chrono::steady_clock::now() < deadline &&
         future.wait_for(0ms) != std::future_status::ready)
  {
    exec.spin_some(10ms);
  }

  ASSERT_EQ(future.wait_for(0ms), std::future_status::ready);
  const auto resp = future.get();
  // Deferred response completes asynchronously without blocking the single-threaded executor.
  // With pcd_save_en=false and 0 accumulated points, Estimator::saveMap() legitimately returns false.
  EXPECT_FALSE(resp->success);
  EXPECT_NE(resp->message.find("saveMap failed"), std::string::npos) << resp->message;

  std::filesystem::remove_all(tmp_dir);
}

TEST_F(Ros2EnvTest, ImuRateOdomUninitializedEstimatorReturnsNullopt)
{
  fast_livo::Config cfg;
  fast_livo_ros2::Ros2AdapterParams adapter;
  fast_livo_ros2::loadConfigFromRos2Yaml(aviaYamlPath(), cfg, adapter);
  cfg.uav.imu_rate_odom = true;
  fast_livo::Estimator est(cfg);
  EXPECT_FALSE(est.propagatedState().has_value());

  // Construct LivoNode with uav.imu_rate_odom=true and verify clean lifecycle.
  auto opts = makeOptionsWithParams(
      aviaYamlPath(),
      {rclcpp::Parameter("uav.imu_rate_odom", true)});
  auto node = std::make_shared<fast_livo_ros2::LivoNode>(opts);
  EXPECT_EQ(node->get_parameter("uav.imu_rate_odom").as_bool(), true);

  auto sub_node = std::make_shared<rclcpp::Node>("imu_rate_odom_sub");
  size_t recv_count = 0;
  auto sub = sub_node->create_subscription<nav_msgs::msg::Odometry>(
      "/fast_livo/odometry/imu_rate", 10,
      [&recv_count](const nav_msgs::msg::Odometry::SharedPtr) { ++recv_count; });

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(sub_node);
  exec.spin_some(20ms);
  EXPECT_EQ(recv_count, 0u);
}

TEST_F(Ros2EnvTest, DestructorWithQueuedSaveMapDoesNotDeadlock)
{
  const auto tmp_dir = std::filesystem::temp_directory_path() / "fast_livo_smoke_dtor";
  std::filesystem::create_directories(tmp_dir);

  auto opts = makeOptionsWithParams(
      aviaYamlPath(),
      {rclcpp::Parameter("output_dir", tmp_dir.string())});
  auto node = std::make_shared<fast_livo_ros2::LivoNode>(opts);
  auto client_node = std::make_shared<rclcpp::Node>("dtor_test_client");
  auto client = client_node->create_client<std_srvs::srv::Trigger>("/fast_livo/save_map");
  ASSERT_TRUE(client->wait_for_service(3s));

  auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
  (void)client->async_send_request(req);
  // Immediately destroy node without spinning further; must exit cleanly.
  node.reset();
  std::filesystem::remove_all(tmp_dir);
}

TEST_F(Ros2EnvTest, OutputRequestGatingTracksSubscribers)
{
  auto opts = makeOptionsWithParams(
      aviaYamlPath(),
      {
          rclcpp::Parameter("publish.pub_effect_point_en", true),
          rclcpp::Parameter("publish.pub_plane_en", true),
      });
  auto node = std::make_shared<fast_livo_ros2::LivoNode>(opts);

  // With zero subscribers, every optional OutputRequest flag must be false.
  {
    const auto req = node->currentOutputRequest();
    EXPECT_FALSE(req.scan_world);
    EXPECT_FALSE(req.scan_world_rgb);
    EXPECT_FALSE(req.effect_points);
    EXPECT_FALSE(req.visual_submap);
    EXPECT_FALSE(req.image_rgb);
    EXPECT_FALSE(req.planes);
    EXPECT_FALSE(req.diagnostics);
  }

  auto sub_node = std::make_shared<rclcpp::Node>("output_req_test_sub");
  auto sub_reg = sub_node->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/fast_livo/cloud_registered", 5, [](const sensor_msgs::msg::PointCloud2::SharedPtr) {});
  auto sub_eff = sub_node->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/fast_livo/cloud_effected", 5, [](const sensor_msgs::msg::PointCloud2::SharedPtr) {});
  auto sub_vmap = sub_node->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/fast_livo/visual_submap", 5, [](const sensor_msgs::msg::PointCloud2::SharedPtr) {});
  auto sub_img = sub_node->create_subscription<sensor_msgs::msg::Image>(
      "/fast_livo/image_rgb", 5, [](const sensor_msgs::msg::Image::SharedPtr) {});
  auto sub_planes = sub_node->create_subscription<visualization_msgs::msg::MarkerArray>(
      "/fast_livo/planes", 5, [](const visualization_msgs::msg::MarkerArray::SharedPtr) {});

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(sub_node);

  const auto deadline = std::chrono::steady_clock::now() + 3s;
  fast_livo::OutputRequest req;
  while (std::chrono::steady_clock::now() < deadline)
  {
    exec.spin_some(20ms);
    req = node->currentOutputRequest();
    if (req.scan_world_rgb && req.effect_points && req.visual_submap &&
        req.image_rgb && req.planes)
    {
      break;
    }
  }

  // LIVO mode enables scan_world_rgb (not scan_world) when cloud_registered has a subscriber.
  EXPECT_FALSE(req.scan_world);
  EXPECT_TRUE(req.scan_world_rgb);
  EXPECT_TRUE(req.effect_points);
  EXPECT_TRUE(req.visual_submap);
  EXPECT_TRUE(req.image_rgb);
  EXPECT_TRUE(req.planes);
  EXPECT_FALSE(req.diagnostics);
}

TEST_F(Ros2EnvTest, MultiVehicleNamespacedNodesGlobalTf)
{
  const std::string yaml = aviaYamlPath();
  auto opts_uav = makeOptionsWithParams(
      yaml,
      {rclcpp::Parameter("frames.frame_prefix", std::string("uav1/"))},
      {"-r", "__ns:=/uav1"});
  auto opts_ugv = makeOptionsWithParams(
      yaml,
      {rclcpp::Parameter("frames.frame_prefix", std::string("ugv1/"))},
      {"-r", "__ns:=/ugv1"});

  auto node_uav = std::make_shared<fast_livo_ros2::LivoNode>(opts_uav);
  auto node_ugv = std::make_shared<fast_livo_ros2::LivoNode>(opts_ugv);
  auto listener_node = std::make_shared<rclcpp::Node>("multi_vehicle_tf_listener");

  // Rule 5: /uav1/tf* and /ugv1/tf* must have 0 publishers.
  EXPECT_EQ(listener_node->count_publishers("/uav1/tf"), 0u);
  EXPECT_EQ(listener_node->count_publishers("/uav1/tf_static"), 0u);
  EXPECT_EQ(listener_node->count_publishers("/ugv1/tf"), 0u);
  EXPECT_EQ(listener_node->count_publishers("/ugv1/tf_static"), 0u);

  tf2_ros::Buffer buffer(listener_node->get_clock());
  tf2_ros::TransformListener listener(buffer);

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node_uav);
  exec.add_node(node_ugv);
  exec.add_node(listener_node);

  bool ok = false;
  const auto deadline = std::chrono::steady_clock::now() + 3s;
  while (std::chrono::steady_clock::now() < deadline)
  {
    exec.spin_some(20ms);
    if (buffer.canTransform("uav1/base_link", "uav1/lidar_link", tf2::TimePointZero) &&
        buffer.canTransform("uav1/base_link", "uav1/camera_optical_frame", tf2::TimePointZero) &&
        buffer.canTransform("ugv1/base_link", "ugv1/lidar_link", tf2::TimePointZero) &&
        buffer.canTransform("ugv1/base_link", "ugv1/camera_optical_frame", tf2::TimePointZero))
    {
      ok = true;
      break;
    }
  }
  ASSERT_TRUE(ok) << "Timed out waiting for both uav1/* and ugv1/* static TF trees on /tf_static";

  // Verify Rule 1: adapter frames are prefixed once (no double prefix).
  EXPECT_EQ(node_uav->adapterParams().frame_odom, "uav1/odom");
  EXPECT_EQ(node_ugv->adapterParams().frame_odom, "ugv1/odom");
}

TEST_F(Ros2EnvTest, SensorDataBestEffortQosReception)
{
  auto opts = makeOptionsWithParams(
      aviaYamlPath(),
      {
          rclcpp::Parameter("qos.input_qos", std::string("sensor_data")),
          rclcpp::Parameter("qos.input_queue_depth", 200),
      },
      {"-r", "~/input/imu:=/r9/imu", "-r", "~/input/lidar:=/r9/lidar",
       "-r", "~/input/image:=/r9/image"});
  auto node = std::make_shared<fast_livo_ros2::LivoNode>(opts);

  // Check actual RMW reliability reported for all 3 subscriptions.
  for (const char *topic : {"/r9/imu", "/r9/lidar", "/r9/image"})
  {
    std::vector<rclcpp::TopicEndpointInfo> infos;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
    while (std::chrono::steady_clock::now() < deadline)
    {
      infos = node->get_subscriptions_info_by_topic(topic);
      if (infos.size() == 1u)
      {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_EQ(infos.size(), 1u) << topic;
    EXPECT_EQ(infos[0].qos_profile().reliability(), rclcpp::ReliabilityPolicy::BestEffort) << topic;
  }

  auto pub_node = std::make_shared<rclcpp::Node>("r9_sensor_data_pub");
  auto pub_imu = pub_node->create_publisher<sensor_msgs::msg::Imu>(
      "/r9/imu", rclcpp::SensorDataQoS());
  auto pub_lidar = pub_node->create_publisher<livox_ros_driver2::msg::CustomMsg>(
      "/r9/lidar", rclcpp::SensorDataQoS());
  auto pub_img = pub_node->create_publisher<sensor_msgs::msg::Image>(
      "/r9/image", rclcpp::SensorDataQoS());

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(pub_node);

  sensor_msgs::msg::Imu imu_msg;
  imu_msg.header.stamp.sec = 10;
  imu_msg.linear_acceleration.z = 9.81;

  livox_ros_driver2::msg::CustomMsg lidar_msg;
  lidar_msg.header.stamp.sec = 10;
  lidar_msg.point_num = 0;

  sensor_msgs::msg::Image img_msg;
  img_msg.header.stamp.sec = 10;
  img_msg.height = 4;
  img_msg.width = 4;
  img_msg.encoding = "mono8";
  img_msg.step = 4;
  img_msg.data.assign(16, 128);

  const auto deadline = std::chrono::steady_clock::now() + 3s;
  while (std::chrono::steady_clock::now() < deadline &&
         (node->rxImuCount() == 0 || node->rxLidarCount() == 0 || node->rxImgCount() == 0))
  {
    pub_imu->publish(imu_msg);
    pub_lidar->publish(lidar_msg);
    pub_img->publish(img_msg);
    exec.spin_some(20ms);
  }
  EXPECT_GE(node->rxImuCount(), 1u);
  EXPECT_GE(node->rxLidarCount(), 1u);
  EXPECT_GE(node->rxImgCount(), 1u);
}

TEST_F(Ros2EnvTest, CompressedImageEndToEndReception)
{
  auto opts = makeOptionsWithParams(
      aviaYamlPath(),
      {rclcpp::Parameter("image_transport", std::string("compressed"))},
      {"-r", "~/input/image:=/cam/image_raw"});
  auto node = std::make_shared<fast_livo_ros2::LivoNode>(opts);
  ASSERT_EQ(node->imageSubscriptionTopic(), "/cam/image_raw/compressed");

  auto pub_node = std::make_shared<rclcpp::Node>("r13_compressed_pub");
  auto pub_cimg = pub_node->create_publisher<sensor_msgs::msg::CompressedImage>(
      "/cam/image_raw/compressed", 10);

  cv::Mat src(8, 8, CV_8UC3, cv::Scalar(40, 80, 120));
  sensor_msgs::msg::CompressedImage cmsg;
  cmsg.header.stamp.sec = 100;
  cmsg.header.stamp.nanosec = 500000000u;
  cmsg.format = "jpeg";
  ASSERT_TRUE(cv::imencode(".jpg", src, cmsg.data));

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(pub_node);

  const auto deadline = std::chrono::steady_clock::now() + 3s;
  while (std::chrono::steady_clock::now() < deadline && node->rxImgCount() == 0)
  {
    pub_cimg->publish(cmsg);
    exec.spin_some(20ms);
  }
  EXPECT_GE(node->rxImgCount(), 1u);
}

TEST_F(Ros2EnvTest, PathMaxPosesAndStrideSlidingWindow)
{
  auto opts = makeOptionsWithParams(
      aviaYamlPath(),
      {
          rclcpp::Parameter("publish.path_max_poses", 3),
          rclcpp::Parameter("publish.path_stride", 2),
      });
  auto node = std::make_shared<fast_livo_ros2::LivoNode>(opts);
  EXPECT_EQ(node->adapterParams().path_max_poses, 3);
  EXPECT_EQ(node->adapterParams().path_stride, 2);

  // Feed 10 1-based poses: stride=2 keeps indices {1, 3, 5, 7, 9};
  // max_poses=3 retains latest 3 -> size capped at 3.
  size_t accepted = 0;
  for (size_t i = 1; i <= 10; ++i)
  {
    geometry_msgs::msg::PoseStamped p;
    p.header.stamp.sec = static_cast<int32_t>(i);
    p.header.frame_id = "odom";
    p.pose.position.x = static_cast<double>(i);
    if (node->recordPathPose(p, i))
    {
      ++accepted;
    }
    EXPECT_LE(node->pathBufferSize(), 3u);
  }
  EXPECT_EQ(accepted, 5u);
  EXPECT_EQ(node->pathBufferSize(), 3u);
}

TEST_F(Ros2EnvTest, LoggingHygieneDebugDisabledAtInfo)
{
  auto logger = rclcpp::get_logger("fast_livo_r11_test");
  // Default severity in ROS 2 is INFO, so DEBUG must be disabled.
  EXPECT_FALSE(fast_livo_ros2::LivoNode::isDebugLogEnabled(logger));
}
