// SPDX-License-Identifier: GPL-2.0-only
#include "fast_livo_ros2/livo_node.hpp"
#include "fast_livo_ros2/msg_conversions.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cv_bridge/cv_bridge.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp_components/register_node_macro.hpp>
#include <rcutils/logging.h>
#include <std_msgs/msg/header.hpp>

#include <cstdlib>
#include <ctime>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace fast_livo_ros2
{

namespace
{

class RclcppLogger final : public fast_livo::Logger
{
public:
  explicit RclcppLogger(rclcpp::Logger logger) : logger_(std::move(logger)) {}

  bool isEnabled(fast_livo::LogLevel level) const override
  {
    int rcutils_level = RCUTILS_LOG_SEVERITY_INFO;
    switch (level)
    {
    case fast_livo::LogLevel::Debug:
      rcutils_level = RCUTILS_LOG_SEVERITY_DEBUG;
      break;
    case fast_livo::LogLevel::Info:
      rcutils_level = RCUTILS_LOG_SEVERITY_INFO;
      break;
    case fast_livo::LogLevel::Warn:
      rcutils_level = RCUTILS_LOG_SEVERITY_WARN;
      break;
    case fast_livo::LogLevel::Error:
      rcutils_level = RCUTILS_LOG_SEVERITY_ERROR;
      break;
    }
    return rcutils_logging_logger_is_enabled_for(logger_.get_name(), rcutils_level);
  }

  void log(fast_livo::LogLevel level, const std::string &msg) override
  {
    switch (level)
    {
    case fast_livo::LogLevel::Debug:
      RCLCPP_DEBUG(logger_, "%s", msg.c_str());
      break;
    case fast_livo::LogLevel::Info:
      RCLCPP_INFO(logger_, "%s", msg.c_str());
      break;
    case fast_livo::LogLevel::Warn:
      RCLCPP_WARN(logger_, "%s", msg.c_str());
      break;
    case fast_livo::LogLevel::Error:
      RCLCPP_ERROR(logger_, "%s", msg.c_str());
      break;
    }
  }

private:
  rclcpp::Logger logger_;
};

std::string formatTimestampNow()
{
  const std::time_t now = std::time(nullptr);
  std::tm tm_buf{};
  localtime_r(&now, &tm_buf);
  std::ostringstream oss;
  oss << std::put_time(&tm_buf, "%Y%m%d_%H%M%S");
  return oss.str();
}

rclcpp::QoS makeInputQos(const Ros2AdapterParams &adapter)
{
  const auto depth = static_cast<size_t>(adapter.input_queue_depth);
  if (adapter.input_qos == "sensor_data")
  {
    return rclcpp::SensorDataQoS().keep_last(depth);
  }
  return rclcpp::QoS(rclcpp::KeepLast(depth)).reliable().durability_volatile();
}

} // namespace

LivoNode::LivoNode(const rclcpp::NodeOptions &options)
    : rclcpp::Node("fast_livo", options)
{
  // Lock Eigen threading & cache sizes before Estimator construction.
  Eigen::setNbThreads(1);
  Eigen::setCpuCacheSizes(32 * 1024, 256 * 1024, 2 * 1024 * 1024);

  declareAndLoadConfig(*this, cfg_, adapter_);

  if (!adapter_.eval_exact_trajectory_output_path.empty() ||
      !adapter_.eval_trajectory_output_path.empty() ||
      !adapter_.eval_timings_output_path.empty())
  {
    if (!trajectory_writer_.open(adapter_.eval_exact_trajectory_output_path,
                                 adapter_.eval_trajectory_output_path,
                                 adapter_.eval_timings_output_path))
    {
      throw std::runtime_error("Failed to open eval output file(s)");
    }
    writer_open_ = true;
  }

  path_msg_.header.frame_id = adapter_.frame_odom;

  // Create publishers before starting worker thread.
  pub_odom_ = create_publisher<nav_msgs::msg::Odometry>(
      "~/odometry", rclcpp::QoS(10).reliable());
  pub_odom_imu_rate_ = create_publisher<nav_msgs::msg::Odometry>(
      "~/odometry/imu_rate", rclcpp::QoS(100).reliable());
  pub_path_ = create_publisher<nav_msgs::msg::Path>(
      "~/path", rclcpp::QoS(1).reliable());
  pub_cloud_registered_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "~/cloud_registered", rclcpp::QoS(5).reliable());
  pub_cloud_effected_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "~/cloud_effected", rclcpp::QoS(5).reliable());
  pub_visual_submap_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "~/visual_submap", rclcpp::QoS(5).reliable());
  const std::string resolved_image_rgb_topic =
      get_node_topics_interface()->resolve_topic_name("~/image_rgb");
  pub_image_rgb_ = image_transport::create_publisher(
      this, resolved_image_rgb_topic, rclcpp::QoS(5).reliable().get_rmw_qos_profile());
  pub_planes_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "~/planes", rclcpp::QoS(5).reliable());

  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  static_tf_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
  publishStaticTf();

  // Resolve default output_dir before Estimator construction if any file-saving option is enabled.
  if (cfg_.output_dir.empty() &&
      (cfg_.pcd_save.pcd_save_en || cfg_.pcd_save.colmap_output_en ||
       cfg_.image_save.img_save_en || cfg_.debug.write_debug_files))
  {
    cfg_.output_dir = resolveOutputDir();
  }

  // Construct worker-owned Preprocess & Estimator before starting subscriptions.
  preprocess_ = std::make_unique<fast_livo::Preprocess>(cfg_.preprocess);
  estimator_ = std::make_unique<fast_livo::Estimator>(
      cfg_, std::make_shared<RclcppLogger>(get_logger()));

  // Subscriptions (strict arrival-order enqueue; zero Preprocess in callbacks).
  const rclcpp::QoS input_qos = makeInputQos(adapter_);
  if (cfg_.preprocess.lidar_type == fast_livo::LidarType::Avia)
  {
    sub_lidar_livox_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
        "~/input/lidar", input_qos,
        [this](const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg) { onLivox(msg); });
  }
  else
  {
    sub_lidar_pc2_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "~/input/lidar", input_qos,
        [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg) { onPointCloud2(msg); });
  }

  sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
      "~/input/imu", input_qos,
      [this](const sensor_msgs::msg::Imu::ConstSharedPtr &msg) { onImu(msg); });

  // Resolve ~/input/image explicitly so namespace & remap apply before image_transport appends
  // transport suffixes (e.g. "/compressed").
  const std::string resolved_img_topic =
      get_node_topics_interface()->resolve_topic_name("~/input/image");
  sub_img_ = image_transport::create_subscription(
      this, resolved_img_topic,
      [this](const sensor_msgs::msg::Image::ConstSharedPtr &msg) { onImage(msg); },
      adapter_.image_transport,
      input_qos.get_rmw_qos_profile());

  // Deferred non-blocking ~/save_map service (Jazzy SharedPtrDeferResponseCallbackWithServiceHandle).
  srv_save_map_ = create_service<std_srvs::srv::Trigger>(
      "~/save_map",
      [this](std::shared_ptr<rclcpp::Service<std_srvs::srv::Trigger>> service_handle,
             std::shared_ptr<rmw_request_id_t> request_header,
             std::shared_ptr<std_srvs::srv::Trigger::Request> request) {
        onSaveMap(std::move(service_handle), std::move(request_header), std::move(request));
      });

  // Launch worker last so any constructor throw above cannot destroy a joinable std::thread.
  worker_ = std::thread([this] { workerLoop(); });

  RCLCPP_INFO(
      get_logger(),
      "LivoNode started (mode=%d, lidar_type=%d, imu_rate_odom=%s, qos=%s, depth=%d, img_transport=%s, img_topic=%s)",
      static_cast<int>(cfg_.slamMode()),
      static_cast<int>(cfg_.preprocess.lidar_type),
      cfg_.uav.imu_rate_odom ? "true" : "false",
      adapter_.input_qos.c_str(),
      adapter_.input_queue_depth,
      adapter_.image_transport.c_str(),
      sub_img_.getTopic().c_str());
}

LivoNode::~LivoNode()
{
  // Graceful shutdown order:
  // 1. Mark shutting down so any queued/in-flight SaveMapCmd replies immediately.
  shutting_down_.store(true);

  // 2. Reset/shutdown all input subscriptions and service endpoint to block new callbacks.
  sub_lidar_livox_.reset();
  sub_lidar_pc2_.reset();
  sub_imu_.reset();
  sub_img_.shutdown();
  srv_save_map_.reset();

  // 3. Signal worker to drain remaining items and exit.
  {
    std::lock_guard<std::mutex> lock(mtx_);
    stop_ = true;
  }
  cv_.notify_all();

  // 4. Join worker thread.
  if (worker_.joinable())
  {
    worker_.join();
  }

  // 5. Emit machine-parseable shutdown summary for run_m2_check.sh.
  size_t rx_lidar = 0;
  size_t rx_imu = 0;
  size_t rx_img = 0;
  size_t max_q = 0;
  {
    std::lock_guard<std::mutex> lock(mtx_);
    rx_lidar = rx_lidar_;
    rx_imu = rx_imu_;
    rx_img = rx_img_;
    max_q = max_queue_depth_;
  }
  RCLCPP_INFO(
      get_logger(),
      "fast_livo shutdown summary: rx_lidar=%zu rx_imu=%zu rx_img=%zu steps=%zu poses=%zu max_queue_depth=%zu",
      rx_lidar, rx_imu, rx_img, steps_, poses_, max_q);

  // 6. Close optional trajectory writer.
  if (writer_open_)
  {
    trajectory_writer_.flush();
    trajectory_writer_.close();
  }
}

void LivoNode::enqueue(QueueItem item, size_t *rx_counter)
{
  size_t qsize = 0;
  {
    std::lock_guard<std::mutex> lock(mtx_);
    if (rx_counter)
    {
      ++(*rx_counter);
    }
    queue_.push_back(std::move(item));
    qsize = queue_.size();
    if (qsize > max_queue_depth_)
    {
      max_queue_depth_ = qsize;
    }
  }
  if (qsize > static_cast<size_t>(adapter_.queue_warn_size))
  {
    RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Worker FIFO depth %zu exceeds queue_warn_size %d",
        qsize, adapter_.queue_warn_size);
  }
  cv_.notify_one();
}

void LivoNode::onLivox(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg)
{
  RCLCPP_DEBUG(get_logger(), "Received Livox CustomMsg (points=%u)", msg->point_num);
  enqueue(msg, &rx_lidar_);
}

void LivoNode::onPointCloud2(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
{
  RCLCPP_DEBUG(get_logger(), "Received PointCloud2 (%ux%u)", msg->width, msg->height);
  enqueue(msg, &rx_lidar_);
}

void LivoNode::onImu(const sensor_msgs::msg::Imu::ConstSharedPtr &msg)
{
  enqueue(toImuSample(*msg), &rx_imu_);
}

void LivoNode::onImage(const sensor_msgs::msg::Image::ConstSharedPtr &msg)
{
  RCLCPP_DEBUG(get_logger(), "Received Image (%ux%u %s)", msg->width, msg->height, msg->encoding.c_str());
  try
  {
    fast_livo::Image img = toImage(msg);
    enqueue(std::move(img), &rx_img_);
  }
  catch (const std::exception &e)
  {
    RCLCPP_WARN(get_logger(), "Failed to convert incoming image: %s", e.what());
  }
}

void LivoNode::onSaveMap(std::shared_ptr<rclcpp::Service<std_srvs::srv::Trigger>> service_handle,
                         std::shared_ptr<rmw_request_id_t> request_header,
                         std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/)
{
  if (shutting_down_.load())
  {
    std_srvs::srv::Trigger::Response resp;
    resp.success = false;
    resp.message = "node shutting down";
    service_handle->send_response(*request_header, resp);
    return;
  }
  enqueue(SaveMapCmd{resolveOutputDir(), std::move(service_handle), std::move(request_header)}, nullptr);
}

std::string LivoNode::resolveOutputDir()
{
  if (!cfg_.output_dir.empty())
  {
    return cfg_.output_dir;
  }
  std::lock_guard<std::mutex> lock(mtx_);
  if (!resolved_output_dir_.empty())
  {
    return resolved_output_dir_;
  }
  const char *home = std::getenv("HOME");
  const std::string base = (home && home[0] != '\0') ? (std::string(home) + "/.ros") : "/tmp";
  resolved_output_dir_ = base + "/fast_livo/" + formatTimestampNow();
  return resolved_output_dir_;
}

void LivoNode::workerLoop()
{
  while (true)
  {
    QueueItem item;
    {
      std::unique_lock<std::mutex> lock(mtx_);
      cv_.wait(lock, [this] { return stop_ || !queue_.empty(); });
      if (queue_.empty() && stop_)
      {
        break;
      }
      item = std::move(queue_.front());
      queue_.pop_front();
    }

    bool fed_sensor = false;

    if (auto *cmd = std::get_if<SaveMapCmd>(&item))
    {
      std_srvs::srv::Trigger::Response resp;
      if (shutting_down_.load())
      {
        resp.success = false;
        resp.message = "node shutting down";
      }
      else
      {
        const bool ok = estimator_->saveMap(cmd->directory);
        resp.success = ok;
        resp.message = ok ? ("saved map to " + cmd->directory)
                          : ("saveMap failed for " + cmd->directory);
      }
      try
      {
        cmd->service->send_response(*cmd->request_header, resp);
      }
      catch (const std::exception &e)
      {
        RCLCPP_WARN(get_logger(), "Failed to send deferred save_map response: %s", e.what());
      }
      continue;
    }
    else if (auto *imu = std::get_if<fast_livo::ImuSample>(&item))
    {
      estimator_->addImu(*imu);
      if (cfg_.uav.imu_rate_odom)
      {
        publishImuRateOdom();
      }
      fed_sensor = true;
    }
    else if (auto *livox = std::get_if<livox_ros_driver2::msg::CustomMsg::ConstSharedPtr>(&item))
    {
      fast_livo::LidarScan scan = preprocessLivox(**livox, *preprocess_);
      estimator_->addLidar(scan);
      fed_sensor = true;
    }
    else if (auto *pc2 = std::get_if<sensor_msgs::msg::PointCloud2::ConstSharedPtr>(&item))
    {
      fast_livo::LidarScan scan = preprocessPointCloud2(**pc2, *preprocess_);
      estimator_->addLidar(scan);
      fed_sensor = true;
    }
    else if (auto *img = std::get_if<fast_livo::Image>(&item))
    {
      estimator_->addImage(*img);
      fed_sensor = true;
    }

    if (fed_sensor)
    {
      while (auto res = estimator_->step(buildOutputRequest()))
      {
        if (res->stage != fast_livo::Stage::Wait)
        {
          ++steps_;
        }
        publishResult(*res);
      }
    }
  }

  if (cfg_.pcd_save.pcd_save_en || cfg_.pcd_save.colmap_output_en)
  {
    const std::string out_dir = resolveOutputDir();
    if (!estimator_->saveMap(out_dir))
    {
      RCLCPP_WARN(get_logger(), "Final saveMap on shutdown failed for '%s'", out_dir.c_str());
    }
  }
}

fast_livo::OutputRequest LivoNode::buildOutputRequest() const
{
  const bool is_livo = (cfg_.slamMode() == fast_livo::SlamMode::Livo);
  const bool has_reg_sub = (pub_cloud_registered_->get_subscription_count() > 0);

  fast_livo::OutputRequest req;
  req.scan_world = !is_livo && has_reg_sub;
  req.scan_world_rgb = is_livo && has_reg_sub;
  req.effect_points = cfg_.publish.pub_effect_point_en &&
                      (pub_cloud_effected_->get_subscription_count() > 0);
  req.visual_submap = is_livo && (pub_visual_submap_->get_subscription_count() > 0);
  req.image_rgb = is_livo && (pub_image_rgb_.getNumSubscribers() > 0);
  req.planes = cfg_.publish.pub_plane_en && (pub_planes_->get_subscription_count() > 0);
  req.diagnostics = false;
  return req;
}

void LivoNode::publishStaticTf()
{
  const StaticExtrinsics ext = computeStaticExtrinsics(cfg_.extrinsic);
  const auto stamp = secToStamp(0.0);

  geometry_msgs::msg::TransformStamped t_lidar;
  t_lidar.header.stamp = stamp;
  t_lidar.header.frame_id = adapter_.frame_base;
  t_lidar.child_frame_id = adapter_.frame_lidar;
  t_lidar.transform.translation.x = ext.t_base_lidar.x();
  t_lidar.transform.translation.y = ext.t_base_lidar.y();
  t_lidar.transform.translation.z = ext.t_base_lidar.z();
  t_lidar.transform.rotation.x = ext.q_base_lidar.x();
  t_lidar.transform.rotation.y = ext.q_base_lidar.y();
  t_lidar.transform.rotation.z = ext.q_base_lidar.z();
  t_lidar.transform.rotation.w = ext.q_base_lidar.w();

  geometry_msgs::msg::TransformStamped t_cam;
  t_cam.header.stamp = stamp;
  t_cam.header.frame_id = adapter_.frame_base;
  t_cam.child_frame_id = adapter_.frame_camera;
  t_cam.transform.translation.x = ext.t_base_camera.x();
  t_cam.transform.translation.y = ext.t_base_camera.y();
  t_cam.transform.translation.z = ext.t_base_camera.z();
  t_cam.transform.rotation.x = ext.q_base_camera.x();
  t_cam.transform.rotation.y = ext.q_base_camera.y();
  t_cam.transform.rotation.z = ext.q_base_camera.z();
  t_cam.transform.rotation.w = ext.q_base_camera.w();

  static_tf_broadcaster_->sendTransform({t_lidar, t_cam});
}

void LivoNode::publishImuRateOdom()
{
  const auto prop = estimator_->propagatedState();
  if (!prop)
  {
    return;
  }

  nav_msgs::msg::Odometry odom;
  odom.header.stamp = secToStamp(prop->t);
  odom.header.frame_id = adapter_.frame_odom;
  odom.child_frame_id = adapter_.frame_base;

  const Eigen::Quaterniond q = Eigen::Quaterniond(prop->R).normalized();
  odom.pose.pose.position.x = prop->p.x();
  odom.pose.pose.position.y = prop->p.y();
  odom.pose.pose.position.z = prop->p.z();
  odom.pose.pose.orientation.x = q.x();
  odom.pose.pose.orientation.y = q.y();
  odom.pose.pose.orientation.z = q.z();
  odom.pose.pose.orientation.w = q.w();

  odom.twist.twist.linear.x = prop->v.x();
  odom.twist.twist.linear.y = prop->v.y();
  odom.twist.twist.linear.z = prop->v.z();

  pub_odom_imu_rate_->publish(odom);
}

bool LivoNode::isDebugLogEnabled(const rclcpp::Logger &logger)
{
  return RclcppLogger(logger).isEnabled(fast_livo::LogLevel::Debug);
}

bool LivoNode::recordPathPose(const geometry_msgs::msg::PoseStamped &pose, size_t pose_index)
{
  // pose_index is 1-based LIO/LO pose index.
  if (pose_index == 0)
  {
    return false;
  }
  if (((pose_index - 1) % static_cast<size_t>(adapter_.path_stride)) != 0)
  {
    return false;
  }
  path_poses_.push_back(pose);
  if (adapter_.path_max_poses > 0 &&
      path_poses_.size() > static_cast<size_t>(adapter_.path_max_poses))
  {
    path_poses_.pop_front();
  }
  return true;
}

void LivoNode::publishResult(const fast_livo::StepResult &res)
{
  if (res.stage == fast_livo::Stage::Wait)
  {
    return;
  }

  if (writer_open_)
  {
    trajectory_writer_.writeStep(res);
  }

  const auto stamp = secToStamp(res.state.t);

  if (res.stage == fast_livo::Stage::Lio || res.stage == fast_livo::Stage::Lo)
  {
    ++poses_;

    const Eigen::Quaterniond q = Eigen::Quaterniond(res.state.R).normalized();

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = adapter_.frame_odom;
    odom.child_frame_id = adapter_.frame_base;
    odom.pose.pose.position.x = res.state.p.x();
    odom.pose.pose.position.y = res.state.p.y();
    odom.pose.pose.position.z = res.state.p.z();
    odom.pose.pose.orientation.x = q.x();
    odom.pose.pose.orientation.y = q.y();
    odom.pose.pose.orientation.z = q.z();
    odom.pose.pose.orientation.w = q.w();
    odom.twist.twist.linear.x = res.state.v.x();
    odom.twist.twist.linear.y = res.state.v.y();
    odom.twist.twist.linear.z = res.state.v.z();
    pub_odom_->publish(odom);

    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = stamp;
    tf_msg.header.frame_id = adapter_.frame_odom;
    tf_msg.child_frame_id = adapter_.frame_base;
    tf_msg.transform.translation.x = res.state.p.x();
    tf_msg.transform.translation.y = res.state.p.y();
    tf_msg.transform.translation.z = res.state.p.z();
    tf_msg.transform.rotation.x = q.x();
    tf_msg.transform.rotation.y = q.y();
    tf_msg.transform.rotation.z = q.z();
    tf_msg.transform.rotation.w = q.w();
    tf_broadcaster_->sendTransform(tf_msg);

    geometry_msgs::msg::PoseStamped pose_stamped;
    pose_stamped.header.stamp = stamp;
    pose_stamped.header.frame_id = adapter_.frame_odom;
    pose_stamped.pose = odom.pose.pose;
    const bool path_updated = recordPathPose(pose_stamped, poses_);
    if (path_updated && pub_path_->get_subscription_count() > 0)
    {
      path_msg_.header.stamp = stamp;
      path_msg_.poses.assign(path_poses_.begin(), path_poses_.end());
      pub_path_->publish(path_msg_);
    }

    if (res.scan_world && !res.scan_world->empty() &&
        pub_cloud_registered_->get_subscription_count() > 0)
    {
      sensor_msgs::msg::PointCloud2 cloud_msg;
      pcl::toROSMsg(*res.scan_world, cloud_msg);
      cloud_msg.header.stamp = stamp;
      cloud_msg.header.frame_id = adapter_.frame_odom;
      pub_cloud_registered_->publish(cloud_msg);
    }

    if (res.effect_points && !res.effect_points->empty() &&
        pub_cloud_effected_->get_subscription_count() > 0)
    {
      sensor_msgs::msg::PointCloud2 cloud_msg;
      pcl::toROSMsg(*res.effect_points, cloud_msg);
      cloud_msg.header.stamp = stamp;
      cloud_msg.header.frame_id = adapter_.frame_odom;
      pub_cloud_effected_->publish(cloud_msg);
    }

    if (!res.planes.empty() && pub_planes_->get_subscription_count() > 0)
    {
      pub_planes_->publish(toPlanesMarkerArray(res.planes, adapter_.frame_odom, stamp));
    }
  }
  else if (res.stage == fast_livo::Stage::Vio)
  {
    if (res.scan_world_rgb && !res.scan_world_rgb->empty() &&
        pub_cloud_registered_->get_subscription_count() > 0)
    {
      sensor_msgs::msg::PointCloud2 cloud_msg;
      pcl::toROSMsg(*res.scan_world_rgb, cloud_msg);
      cloud_msg.header.stamp = stamp;
      cloud_msg.header.frame_id = adapter_.frame_odom;
      pub_cloud_registered_->publish(cloud_msg);
    }

    if (res.visual_submap && !res.visual_submap->empty() &&
        pub_visual_submap_->get_subscription_count() > 0)
    {
      sensor_msgs::msg::PointCloud2 cloud_msg;
      pcl::toROSMsg(*res.visual_submap, cloud_msg);
      cloud_msg.header.stamp = stamp;
      cloud_msg.header.frame_id = adapter_.frame_odom;
      pub_visual_submap_->publish(cloud_msg);
    }

    if (!res.image_rgb.empty() && pub_image_rgb_.getNumSubscribers() > 0)
    {
      std_msgs::msg::Header header;
      header.stamp = stamp;
      header.frame_id = adapter_.frame_camera;
      pub_image_rgb_.publish(cv_bridge::CvImage(header, "bgr8", res.image_rgb).toImageMsg());
    }
  }
}

} // namespace fast_livo_ros2

RCLCPP_COMPONENTS_REGISTER_NODE(fast_livo_ros2::LivoNode)
