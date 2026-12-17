// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#pragma once

#include <memory>
#include <string>

#include <diagnostic_updater/diagnostic_updater.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include "common/config/config_manager.hpp"
#include "common/health/frame_outcome.hpp"
#include "common/health/health_tracker.hpp"
#include "common/tf/ros2_transform_provider.hpp"
#include "frontends/filter_frontend.hpp"

namespace robot_self_filter_ros
{

/**
 * \brief Shared ROS node lifecycle hosting one fixed sensor message frontend.
 *
 * The host owns strict parameter loading, TF, model construction, markers,
 * health, and diagnostics.  The frontend owns all typed ROS I/O and processing.
 */
class SelfFilterNodeHost final : public rclcpp::Node
{
public:
  explicit SelfFilterNodeHost(
    std::unique_ptr<FilterFrontend> frontend,
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  tf2_ros::Buffer & tfBuffer() {return tf_buffer_;}
  Ros2TransformProvider & transformProvider() {return *transform_provider_;}
  rclcpp::QoS outputQos() const {return rclcpp::QoS(10).reliable().durability_volatile();}

  void reportDropped(
    unsigned char level,
    const std::string & message,
    const FrameOutcome & outcome) noexcept;

  void reportPublished(
    const FrameOutcome & outcome,
    const robot_self_filter_pipeline::FilterExecutionStats & stats,
    double input_age_sec,
    double processing_ms,
    const std::string & message) noexcept;

private:
  void initialize();
  void publishMarkers(
    const visualization_msgs::msg::MarkerArray & markers,
    bool enabled,
    const std::string & topic);
  void produceDiagnostics(diagnostic_updater::DiagnosticStatusWrapper & status);

  tf2_ros::Buffer tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<Ros2TransformProvider> transform_provider_;
  // Owns startup configuration and its ROS parameter change guard.
  std::unique_ptr<ConfigManager> config_manager_;

  std::unique_ptr<HealthTracker> health_tracker_;
  std::unique_ptr<diagnostic_updater::Updater> diagnostic_updater_;

  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;

  // Must remain last: the frontend and its callbacks/frame adapter are
  // destroyed before the TF, health and diagnostics state they borrow.
  std::unique_ptr<FilterFrontend> frontend_;
};

int runSelfFilter(
  int argc, char ** argv,
  std::unique_ptr<FilterFrontend> (*make_frontend)(), const char * executable);

}  // namespace robot_self_filter_ros
