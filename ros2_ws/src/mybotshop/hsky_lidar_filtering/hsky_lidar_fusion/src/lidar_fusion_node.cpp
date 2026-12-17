// Copyright 2026 petropoulakis
//
// Use of this source code is governed by a BSD-style
// license that can be found in the LICENSE file or at
// https://developers.google.com/open-source/licenses/bsd

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "hsky_lidar_fusion/fusion_core.hpp"
#include "message_filters/subscriber.h"
#include "message_filters/sync_policies/approximate_time.h"
#include "message_filters/synchronizer.h"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2/LinearMath/Transform.h"
#include "tf2/exceptions.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace hsky_lidar_fusion
{

class PointCloudFusionNode final : public rclcpp::Node
{
public:
  using PointCloud2 = sensor_msgs::msg::PointCloud2;
  using PointT = pcl::PointXYZ;
  using Cloud = pcl::PointCloud<PointT>;
  using SyncPolicy =
    message_filters::sync_policies::ApproximateTime<PointCloud2, PointCloud2>;
  using Synchronizer = message_filters::Synchronizer<SyncPolicy>;

  PointCloudFusionNode()
  : Node("lidar_fusion"),
    tf_buffer_(get_clock())
  {
    declareAndReadParameters();
    validateParameters();
    freezeStartupParameters();
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(tf_buffer_);

    const auto output_qos = rclcpp::QoS(rclcpp::KeepLast(10))
      .reliable()
      .durability_volatile();
    fused_cloud_pub_ = create_publisher<PointCloud2>(output_topic_, output_qos);

    const auto sensor_qos = rclcpp::SensorDataQoS();
    ouster_sub_.subscribe(this, ouster_topic_, sensor_qos.get_rmw_qos_profile());
    hokuyo_sub_.subscribe(this, hokuyo_topic_, sensor_qos.get_rmw_qos_profile());

    synchronizer_ = std::make_shared<Synchronizer>(
      SyncPolicy(sync_queue_size_), ouster_sub_, hokuyo_sub_);
    synchronizer_->setMaxIntervalDuration(
      rclcpp::Duration::from_seconds(sync_slop_sec_));
    synchronizer_->registerCallback(
      std::bind(
        &PointCloudFusionNode::fusionCallback, this,
        std::placeholders::_1, std::placeholders::_2));

    last_successful_output_time_ = std::chrono::steady_clock::now();
    if (watchdog_enabled_) {
      const auto watchdog_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / watchdog_check_rate_hz_));
      watchdog_timer_ = create_wall_timer(
        watchdog_period, std::bind(&PointCloudFusionNode::watchdogCallback, this));
    }

    RCLCPP_INFO(
      get_logger(),
      "PointCloud fusion ready: Ouster '%s' + Hokuyo '%s' -> '%s' in frame '%s' "
      "(fixed frame: '%s', sync slop: %.3f s, max_age=%.3f s, "
      "max_future_skew=%.3f s, watchdog=%s timeout=%.3f s check=%.1f Hz). "
      "No extra fusion filtering is applied.",
      ouster_topic_.c_str(), hokuyo_topic_.c_str(), output_topic_.c_str(),
      target_frame_.c_str(), fixed_frame_.empty() ? "disabled" : fixed_frame_.c_str(),
      sync_slop_sec_, max_input_age_sec_, max_future_skew_sec_,
      watchdog_enabled_ ? "on" : "off", watchdog_timeout_sec_, watchdog_check_rate_hz_);
  }

private:
  static std::string normalizeFrame(std::string frame)
  {
    while (!frame.empty() && frame.front() == '/') {
      frame.erase(frame.begin());
    }
    return frame;
  }

  void declareAndReadParameters()
  {
    const auto & overrides = get_node_parameters_interface()->get_parameter_overrides();
    for (const std::string legacy_name : {"tf_timeout", "max_input_age", "sync_slop"}) {
      if (overrides.find(legacy_name) != overrides.end()) {
        throw std::invalid_argument(
                "Unsupported Fusion parameter '" + legacy_name +
                "'; use '" + legacy_name + "_sec'");
      }
    }
    ouster_topic_ = declare_parameter<std::string>(
      "ouster_topic", "sensors/lidar/ouster/points_downsampled");
    hokuyo_topic_ = declare_parameter<std::string>(
      "hokuyo_topic", "sensors/lidar/hokuyo/points_self_filtered");
    output_topic_ = declare_parameter<std::string>(
      "output_topic", "sensors/lidar/fused/points_merged");

    target_frame_ = normalizeFrame(
      declare_parameter<std::string>("target_frame", "base_footprint"));
    fixed_frame_ = normalizeFrame(
      declare_parameter<std::string>("fixed_frame", "odom"));

    sync_queue_size_ = declare_parameter<int>("sync_queue_size", 10);
    sync_slop_sec_ = declare_parameter<double>("sync_slop_sec", 0.06);
    tf_timeout_sec_ = declare_parameter<double>("tf_timeout_sec", 0.10);
    max_input_age_sec_ = declare_parameter<double>("max_input_age_sec", 0.5);
    max_future_skew_sec_ = declare_parameter<double>("max_future_skew_sec", 0.10);

    watchdog_enabled_ = declare_parameter<bool>("watchdog.enabled", true);
    watchdog_timeout_sec_ = declare_parameter<double>("watchdog.timeout_sec", 0.5);
    watchdog_check_rate_hz_ = declare_parameter<double>("watchdog.check_rate_hz", 10.0);
  }

  void validateParameters() const
  {
    if (ouster_topic_.empty() || hokuyo_topic_.empty() || output_topic_.empty()) {
      throw std::invalid_argument("Input and output topic names must not be empty");
    }
    if (target_frame_.empty()) {
      throw std::invalid_argument("target_frame must not be empty");
    }
    if (sync_queue_size_ <= 0 || !std::isfinite(sync_slop_sec_) || sync_slop_sec_ <= 0.0) {
      throw std::invalid_argument(
              "sync_queue_size must be > 0 and sync_slop_sec must be finite and > 0");
    }
    if (!std::isfinite(tf_timeout_sec_) || !std::isfinite(max_input_age_sec_) ||
      !std::isfinite(max_future_skew_sec_) || tf_timeout_sec_ < 0.0 ||
      max_input_age_sec_ < 0.0 || max_future_skew_sec_ < 0.0)
    {
      throw std::invalid_argument(
              "tf_timeout_sec, max_input_age_sec and max_future_skew_sec "
              "must be finite and >= 0");
    }
    if (!std::isfinite(watchdog_timeout_sec_) || !std::isfinite(watchdog_check_rate_hz_)) {
      throw std::invalid_argument(
              "watchdog.timeout_sec and watchdog.check_rate_hz must be finite");
    }
    if (watchdog_enabled_ &&
      (!(watchdog_timeout_sec_ > 0.0) || !(watchdog_check_rate_hz_ > 0.0)))
    {
      throw std::invalid_argument(
              "watchdog.timeout_sec and watchdog.check_rate_hz must be > 0 when enabled");
    }
  }

  void freezeStartupParameters()
  {
    const auto normalized = set_parameters_atomically(
      {
        rclcpp::Parameter("target_frame", target_frame_),
        rclcpp::Parameter("fixed_frame", fixed_frame_)});
    if (!normalized.successful) {
      throw std::runtime_error("Cannot write normalized Fusion frames: " + normalized.reason);
    }

    // The callbacks below consume startup copies. Keep ROS introspection equal
    // to those copies without restricting clock or TF component parameters.
    std::unordered_map<std::string, rclcpp::ParameterValue> startup_values;
    for (const auto * name : {
        "ouster_topic", "hokuyo_topic", "output_topic", "target_frame", "fixed_frame",
        "sync_queue_size", "sync_slop_sec", "tf_timeout_sec", "max_input_age_sec",
        "max_future_skew_sec", "watchdog.enabled", "watchdog.timeout_sec",
        "watchdog.check_rate_hz"})
    {
      startup_values.emplace(name, get_parameter(name).get_parameter_value());
    }
    parameter_guard_ = add_on_set_parameters_callback(
      [startup_values = std::move(startup_values)](
        const std::vector<rclcpp::Parameter> & updates)
      {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto & parameter : updates) {
          const auto entry = startup_values.find(parameter.get_name());
          if (entry != startup_values.end() &&
          parameter.get_parameter_value() != entry->second)
          {
            result.successful = false;
            result.reason = "Parameter '" + parameter.get_name() +
            "' is fixed at startup; restart Fusion to change it";
            break;
          }
        }
        return result;
      });
  }

  bool inputIsTooOld(const rclcpp::Time & stamp) const
  {
    if (max_input_age_sec_ <= 0.0) {
      return false;
    }

    try {
      const double age_sec = (now() - stamp).seconds();
      return std::isfinite(age_sec) && age_sec > max_input_age_sec_;
    } catch (const std::runtime_error &) {
      // ROS time may legitimately jump during simulation startup/reset.
      return false;
    }
  }

  bool inputIsTooFarInFuture(const rclcpp::Time & stamp) const
  {
    try {
      const double age_sec = (now() - stamp).seconds();
      return !std::isfinite(age_sec) || age_sec < -max_future_skew_sec_;
    } catch (const std::runtime_error &) {
      // ROS time may legitimately jump during simulation startup/reset.
      return false;
    }
  }

  void watchdogCallback()
  {
    if (!watchdog_enabled_) {
      return;
    }

    const auto current_time = std::chrono::steady_clock::now();
    const double silence_sec =
      std::chrono::duration<double>(current_time - last_successful_output_time_).count();
    if (silence_sec > watchdog_timeout_sec_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "LiDAR fusion processing watchdog: no successfully published fused PointCloud2 "
        "for %.3f s (timeout %.3f s, check %.1f Hz). Check input topics, timestamps, "
        "synchronization and TF. A safety supervisor should stop/degrade motion.",
        silence_sec, watchdog_timeout_sec_, watchdog_check_rate_hz_);
    }
  }

  tf2::Transform transformBetweenTimes(
    const std::string & source_frame,
    const rclcpp::Time & source_time,
    const rclcpp::Time & target_time)
  {
    const std::string normalized_source = normalizeFrame(source_frame);
    if (normalized_source.empty()) {
      throw tf2::InvalidArgumentException("Input PointCloud2 has an empty frame_id");
    }

    if (normalized_source == target_frame_ && source_time == target_time) {
      return tf2::Transform::getIdentity();
    }

    geometry_msgs::msg::TransformStamped transform_msg;
    const auto timeout = rclcpp::Duration::from_seconds(tf_timeout_sec_);

    if (!fixed_frame_.empty()) {
      transform_msg = tf_buffer_.lookupTransform(
        target_frame_, target_time,
        normalized_source, source_time,
        fixed_frame_, timeout);
    } else {
      transform_msg = tf_buffer_.lookupTransform(
        target_frame_, normalized_source, source_time, timeout);
    }

    tf2::Transform transform;
    tf2::fromMsg(transform_msg.transform, transform);
    return transform;
  }

  void fusionCallback(
    const PointCloud2::ConstSharedPtr & ouster_cloud,
    const PointCloud2::ConstSharedPtr & hokuyo_cloud)
  {
    if (ouster_cloud->header.frame_id.empty() || hokuyo_cloud->header.frame_id.empty()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Dropping synchronized PointCloud2 pair because an input frame_id is empty");
      return;
    }

    const rclcpp::Time ouster_time(ouster_cloud->header.stamp);
    const rclcpp::Time hokuyo_time(hokuyo_cloud->header.stamp);
    const rclcpp::Time output_time =
      ouster_time > hokuyo_time ? ouster_time : hokuyo_time;

    if (inputIsTooFarInFuture(ouster_time) || inputIsTooFarInFuture(hokuyo_time)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Dropping synchronized PointCloud2 pair because at least one input timestamp is "
        "more than %.3f s in the future",
        max_future_skew_sec_);
      return;
    }

    if (inputIsTooOld(ouster_time) || inputIsTooOld(hokuyo_time)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Dropping synchronized PointCloud2 pair because at least one input is stale "
        "(max age %.3f s)",
        max_input_age_sec_);
      return;
    }

    try {
      const auto ouster_to_target = transformBetweenTimes(
        ouster_cloud->header.frame_id, ouster_time, output_time);
      const auto hokuyo_to_target = transformBetweenTimes(
        hokuyo_cloud->header.frame_id, hokuyo_time, output_time);

      Cloud::Ptr ouster_xyz = transformFiniteCloud(*ouster_cloud, ouster_to_target);
      Cloud::Ptr hokuyo_xyz = transformFiniteCloud(*hokuyo_cloud, hokuyo_to_target);

      PointCloud2 output = concatenateClouds(
        *ouster_xyz, *hokuyo_xyz, output_time, target_frame_);
      fused_cloud_pub_->publish(output);

      // The watchdog represents successful usable output, not merely packet arrival.
      last_successful_output_time_ = std::chrono::steady_clock::now();

      RCLCPP_DEBUG_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Fused PointCloud2: Ouster=%zu Hokuyo=%zu output=%zu",
        ouster_xyz->points.size(), hokuyo_xyz->points.size(),
        ouster_xyz->points.size() + hokuyo_xyz->points.size());
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Dropping synchronized PointCloud2 pair: TF unavailable: %s", ex.what());
    } catch (const std::exception & ex) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Dropping synchronized PointCloud2 pair: fusion processing failed: %s", ex.what());
    }
  }

  std::string ouster_topic_;
  std::string hokuyo_topic_;
  std::string output_topic_;
  std::string target_frame_;
  std::string fixed_frame_;

  int sync_queue_size_{10};
  double sync_slop_sec_{0.06};
  double tf_timeout_sec_{0.10};
  double max_input_age_sec_{0.5};
  double max_future_skew_sec_{0.10};

  bool watchdog_enabled_{true};
  double watchdog_timeout_sec_{0.5};
  double watchdog_check_rate_hz_{10.0};
  std::chrono::steady_clock::time_point last_successful_output_time_;

  tf2_ros::Buffer tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  message_filters::Subscriber<PointCloud2> ouster_sub_;
  message_filters::Subscriber<PointCloud2> hokuyo_sub_;
  std::shared_ptr<Synchronizer> synchronizer_;
  rclcpp::Publisher<PointCloud2>::SharedPtr fused_cloud_pub_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
  rclcpp::Node::OnSetParametersCallbackHandle::SharedPtr parameter_guard_;
};

}  // namespace hsky_lidar_fusion

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<hsky_lidar_fusion::PointCloudFusionNode>());
  } catch (const std::exception & ex) {
    RCLCPP_FATAL(rclcpp::get_logger("lidar_fusion"), "%s", ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
