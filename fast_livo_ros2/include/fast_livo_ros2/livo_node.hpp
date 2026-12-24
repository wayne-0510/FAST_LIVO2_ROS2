// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "fast_livo/core/config.h"
#include "fast_livo/core/estimator.h"
#include "fast_livo/core/preprocess.h"
#include "fast_livo/core/types.h"
#include "fast_livo_ros2/config_loader.hpp"
#include "fast_livo_ros2/trajectory_writer.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <image_transport/image_transport.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <variant>

namespace fast_livo_ros2
{

class LivoNode : public rclcpp::Node
{
public:
  explicit LivoNode(const rclcpp::NodeOptions &options);
  ~LivoNode() override;

  std::string imageSubscriptionTopic() const { return sub_img_.getTopic(); }
  std::string imageRgbPublisherTopic() const { return pub_image_rgb_.getTopic(); }
  fast_livo::OutputRequest currentOutputRequest() const { return buildOutputRequest(); }
  bool hasSavedOutputDir() const
  {
    std::lock_guard<std::mutex> lock(mtx_);
    return !resolved_output_dir_.empty();
  }
  const Ros2AdapterParams &adapterParams() const { return adapter_; }
  bool recordPathPose(const geometry_msgs::msg::PoseStamped &pose, size_t pose_index);
  size_t pathBufferSize() const { return path_poses_.size(); }
  size_t poseCount() const { return poses_; }
  size_t rxLidarCount() const
  {
    std::lock_guard<std::mutex> lock(mtx_);
    return rx_lidar_;
  }
  size_t rxImuCount() const
  {
    std::lock_guard<std::mutex> lock(mtx_);
    return rx_imu_;
  }
  size_t rxImgCount() const
  {
    std::lock_guard<std::mutex> lock(mtx_);
    return rx_img_;
  }
  static bool isDebugLogEnabled(const rclcpp::Logger &logger);

private:
  struct SaveMapCmd
  {
    std::string directory;
    std::shared_ptr<rclcpp::Service<std_srvs::srv::Trigger>> service;
    std::shared_ptr<rmw_request_id_t> request_header;
  };

  using QueueItem = std::variant<
      fast_livo::ImuSample,
      livox_ros_driver2::msg::CustomMsg::ConstSharedPtr,
      sensor_msgs::msg::PointCloud2::ConstSharedPtr,
      fast_livo::Image,
      SaveMapCmd>;

  void onLivox(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg);
  void onPointCloud2(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg);
  void onImu(const sensor_msgs::msg::Imu::ConstSharedPtr &msg);
  void onImage(const sensor_msgs::msg::Image::ConstSharedPtr &msg);
  void onSaveMap(std::shared_ptr<rclcpp::Service<std_srvs::srv::Trigger>> service_handle,
                 std::shared_ptr<rmw_request_id_t> request_header,
                 std::shared_ptr<std_srvs::srv::Trigger::Request> request);

  void enqueue(QueueItem item, size_t *rx_counter);
  void workerLoop();

  fast_livo::OutputRequest buildOutputRequest() const;
  void publishStaticTf();
  void publishImuRateOdom();
  void publishResult(const fast_livo::StepResult &res);
  std::string resolveOutputDir();

  fast_livo::Config cfg_;
  Ros2AdapterParams adapter_;
  std::string resolved_output_dir_;

  // Worker-owned objects (never touched from ROS callback threads).
  std::unique_ptr<fast_livo::Preprocess> preprocess_;
  std::unique_ptr<fast_livo::Estimator> estimator_;
  TrajectoryWriter trajectory_writer_;
  bool writer_open_ = false;
  nav_msgs::msg::Path path_msg_;
  std::deque<geometry_msgs::msg::PoseStamped> path_poses_;

  // Publishers & TF broadcasters.
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_imu_rate_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud_registered_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud_effected_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_visual_submap_;
  image_transport::Publisher pub_image_rgb_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_planes_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;

  // Subscriptions & services.
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_lidar_livox_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_lidar_pc2_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  image_transport::Subscriber sub_img_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_save_map_;

  // Single FIFO queue & worker lifecycle.
  std::atomic<bool> shutting_down_{false};
  mutable std::mutex mtx_;
  std::condition_variable cv_;
  std::deque<QueueItem> queue_;
  bool stop_ = false;
  std::thread worker_;

  // Telemetry counters (protected by mtx_ for rx/max_queue, worker-only for steps/poses).
  size_t rx_lidar_ = 0;
  size_t rx_imu_ = 0;
  size_t rx_img_ = 0;
  size_t max_queue_depth_ = 0;
  size_t steps_ = 0;
  size_t poses_ = 0;
};

} // namespace fast_livo_ros2
