// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#include "node/self_filter_node_host.hpp"

#include <exception>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <utility>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>

#include "common/marker/model_markers.hpp"
#include "hsky_self_filtering_core/model/collision_body.h"

namespace robot_self_filter_ros
{
namespace
{

void logReportingFailureNoexcept(
  rclcpp::Node & node,
  const char * const operation,
  const char * const detail) noexcept
{
  try {
    RCLCPP_ERROR_THROTTLE(
      node.get_logger(), *node.get_clock(), 5000,
      "Self-filter %s failed: %s",
      operation ? operation : "health reporting",
      detail ? detail : "unknown exception");
  } catch (...) {
  }
}

const FrontendDescriptor & requireDescriptor(
  const std::unique_ptr<FilterFrontend> & frontend)
{
  if (!frontend) {
    throw std::invalid_argument("Self-filter node host requires a frontend");
  }

  const FrontendDescriptor & descriptor = frontend->descriptor();
  if (descriptor.default_node_name.empty()) {
    throw std::invalid_argument("Self-filter frontend default node name must not be empty");
  }
  if (descriptor.hardware_id.empty() || descriptor.diagnostic_task.empty()) {
    throw std::invalid_argument(
            "Self-filter frontend hardware ID and diagnostic task must not be empty");
  }

  return descriptor;
}

}  // namespace

SelfFilterNodeHost::SelfFilterNodeHost(
  std::unique_ptr<FilterFrontend> frontend,
  const rclcpp::NodeOptions & options)
: Node(requireDescriptor(frontend).default_node_name, options),
  tf_buffer_(get_clock()),
  frontend_(std::move(frontend))
{
  try {
    initialize();
  } catch (const std::exception & exception) {
    const FrontendDescriptor & descriptor = frontend_->descriptor();
    RCLCPP_FATAL(
      get_logger(), "%s startup failed: %s",
      descriptor.diagnostic_task.c_str(), exception.what());
    throw;
  }
}

void SelfFilterNodeHost::initialize()
{
  // Load the selected frontend's parameters once, then build its fixed model.
  const FrontendDescriptor & descriptor = frontend_->descriptor();
  config_manager_ = std::make_unique<ConfigManager>(*this, descriptor.kind);
  const LoadedParameters parameters = config_manager_->loadParameters();
  const FrontendRuntimeConfig & runtime_config = parameters.runtime_config;
  // ConfigManager has validated and normalized the fixed startup settings.

  robot_self_filter_model::CollisionBodies collision_bodies = robot_self_filter_model::buildCollisionBodies(parameters.model_source);
  const std::size_t configured_bodies = collision_bodies.size();
  const visualization_msgs::msg::MarkerArray markers = makeModelMarkers(
    parameters.model_source,
    collision_bodies);

  // All shared state must exist before the frontend can borrow this host.
  transform_provider_ = std::make_unique<Ros2TransformProvider>(
    tf_buffer_,
    get_clock()->get_clock_type(), runtime_config.tf_timeout);

  health_tracker_ = std::make_unique<HealthTracker>(
    runtime_config.output_timeout_sec,
    parameters.model_source,
    parameters.filter_config.mode);

  robot_self_filter_pipeline::FilterExecutionStats initial_stats;

  initial_stats.configured_units = configured_bodies;
  health_tracker_->recordFrame(
    initial_stats, 0.0, 0.0,
    diagnostic_msgs::msg::DiagnosticStatus::WARN,
    "waiting for input", false);

  diagnostic_updater_ = std::make_unique<diagnostic_updater::Updater>(this, 0.1);
  diagnostic_updater_->setHardwareID(descriptor.hardware_id);
  diagnostic_updater_->add(
    descriptor.diagnostic_task, this, &SelfFilterNodeHost::produceDiagnostics);

  // The frontend creates its adapter and typed ROS endpoints after host setup.
  frontend_->start(*this, parameters, std::move(collision_bodies));
  publishMarkers(markers, runtime_config.publish_markers, runtime_config.marker_topic);

  // Invalid configuration must fail before starting a background TF executor.
  // Frontend callbacks run only after construction, when the host is spun.
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(tf_buffer_);
}

void SelfFilterNodeHost::publishMarkers(
  const visualization_msgs::msg::MarkerArray & markers,
  const bool enabled,
  const std::string & topic)
{
  if (!enabled) {
    return;
  }

  marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
    topic, rclcpp::QoS(1).reliable().transient_local());
  marker_pub_->publish(markers);
}

void SelfFilterNodeHost::produceDiagnostics(
  diagnostic_updater::DiagnosticStatusWrapper & status)
{
  health_tracker_->populateDiagnostics(status);
}

void SelfFilterNodeHost::reportDropped(
  const unsigned char level,
  const std::string & message,
  const FrameOutcome & outcome) noexcept
{
  try {
    health_tracker_->recordStatus(level, message);
  } catch (const std::exception & exception) {
    logReportingFailureNoexcept(*this, "health status update", exception.what());
  } catch (...) {
    logReportingFailureNoexcept(*this, "health status update", "unknown exception");
  }
  if (outcome.requestsImmediateDiagnosticUpdate()) {
    try {
      diagnostic_updater_->force_update();
    } catch (const std::exception & exception) {
      logReportingFailureNoexcept(*this, "diagnostic force-update", exception.what());
    } catch (...) {
      logReportingFailureNoexcept(*this, "diagnostic force-update", "unknown exception");
    }
  }
}

void SelfFilterNodeHost::reportPublished(
  const FrameOutcome & outcome,
  const robot_self_filter_pipeline::FilterExecutionStats & stats,
  const double input_age_sec,
  const double processing_ms,
  const std::string & message) noexcept
{
  const bool successful_output =
    outcome.disposition == FrameDisposition::Filtered && !stats.passthrough;
  const unsigned char level = successful_output ?
    diagnostic_msgs::msg::DiagnosticStatus::OK :
    diagnostic_msgs::msg::DiagnosticStatus::ERROR;
  try {
    health_tracker_->recordFrame(
      stats, input_age_sec, processing_ms, level, message, successful_output);
  } catch (const std::exception & exception) {
    logReportingFailureNoexcept(*this, "health frame update", exception.what());
  } catch (...) {
    logReportingFailureNoexcept(*this, "health frame update", "unknown exception");
  }
  if (outcome.requestsImmediateDiagnosticUpdate()) {
    try {
      diagnostic_updater_->force_update();
    } catch (const std::exception & exception) {
      logReportingFailureNoexcept(*this, "diagnostic force-update", exception.what());
    } catch (...) {
      logReportingFailureNoexcept(*this, "diagnostic force-update", "unknown exception");
    }
  }
}

int runSelfFilter(
  int argc, char ** argv,
  std::unique_ptr<FilterFrontend> (*make_frontend)(), const char * executable)
{
  rclcpp::init(argc, argv);
  int status = 0;
  try {
    auto node = std::make_shared<SelfFilterNodeHost>(make_frontend());
    rclcpp::spin(node);
  } catch (const std::exception & error) {
    std::cerr << executable << " startup failed: " << error.what() << '\n';
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}

}  // namespace robot_self_filter_ros
