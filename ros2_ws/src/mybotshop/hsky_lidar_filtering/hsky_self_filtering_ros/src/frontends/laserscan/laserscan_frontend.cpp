// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#include "frontends/filter_frontend.hpp"

#include <chrono>
#include <cstddef>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "common/config/config_manager.hpp"
#include "common/health/timestamp_guard.hpp"
#include "frontends/laserscan/laserscan_frame_adapter.hpp"
#include "node/self_filter_node_host.hpp"

namespace robot_self_filter_ros
{
namespace
{

/**
 * \brief LaserScan ROS I/O and processing policy hosted by SelfFilterNodeHost.
 *
 * The concrete frontend is private to this translation unit. Users construct it
 * through makeLaserScanFrontend() and depend only on FilterFrontend.
 */
class LaserScanFrontend final : public FilterFrontend
{
public:
  const FrontendDescriptor & descriptor() const override;

  void start(
    SelfFilterNodeHost & host,
    const LoadedParameters & parameters,
    robot_self_filter_model::CollisionBodies collision_bodies) override;

private:
  void scanCallback(sensor_msgs::msg::LaserScan::ConstSharedPtr scan) noexcept;
  void recordCallbackFailure(const char * message) noexcept;

  // The owning host outlives this frontend, its subscriptions and its adapter.
  SelfFilterNodeHost * host_ = nullptr;
  std::unique_ptr<LaserScanFrameAdapter> frame_adapter_;
  std::unique_ptr<TimestampGuard> timestamp_guard_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
};

const FrontendDescriptor & LaserScanFrontend::descriptor() const
{
  static const FrontendDescriptor descriptor{
    FrontendKind::LaserScan,
    "laserscan_self_filter",
    "hsky_laserscan_self_filter",
    "LaserScan self filter"};
  return descriptor;
}

void LaserScanFrontend::start(
  SelfFilterNodeHost & host,
  const LoadedParameters & parameters,
  robot_self_filter_model::CollisionBodies collision_bodies)
{
  if (host_ != nullptr) {
    throw std::logic_error("LaserScan frontend may only be started once");
  }
  host_ = &host;
  const FrontendRuntimeConfig & runtime_config = parameters.runtime_config;
  const LaserScanFrontendConfig & config = parameters.laser_scan_config;
  const std::size_t configured_bodies = collision_bodies.size();

  LaserScanFrameConfig frame_config;
  frame_config.filter_frame = runtime_config.filter_frame;
  frame_config.tf_timeout = runtime_config.tf_timeout;
  frame_config.motion_compensation_enabled = config.motion_compensation_enabled;
  frame_config.fixed_frame = config.fixed_frame;
  frame_adapter_ = createLaserScanFrameAdapter(
    frame_config, host.tfBuffer(),
    host.get_clock()->get_clock_type(), std::move(collision_bodies),
    parameters.filter_config, host.transformProvider());
  timestamp_guard_ = std::make_unique<TimestampGuard>(
    runtime_config.max_input_age_sec,
    runtime_config.max_future_skew_sec,
    "scan");

  auto & node = host;
  const rclcpp::QoS output_qos = host.outputQos();
  scan_pub_ = node.create_publisher<sensor_msgs::msg::LaserScan>(
    config.output_scan_topic, output_qos);
  cloud_pub_ = node.create_publisher<sensor_msgs::msg::PointCloud2>(
    config.output_cloud_topic, output_qos);
  scan_sub_ = node.create_subscription<sensor_msgs::msg::LaserScan>(
    config.input_topic, rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::LaserScan::ConstSharedPtr scan) {
      // Humble callback traits reject noexcept member pointers; this ordinary
      // lambda immediately crosses the frontend's no-throw boundary.
      scanCallback(std::move(scan));
    });

  RCLCPP_INFO(
    node.get_logger(),
    "LaserScan self filter ready: '%s' -> '%s' + '%s', model=%s bodies=%zu frame='%s'",
    scan_sub_->get_topic_name(), scan_pub_->get_topic_name(), cloud_pub_->get_topic_name(),
    robot_self_filter_model::modelSourceName(parameters.model_source), configured_bodies,
    runtime_config.filter_frame.c_str());
}

void LaserScanFrontend::scanCallback(
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan) noexcept
{
  try {
    if (!host_ || !frame_adapter_ || !timestamp_guard_) {
      throw std::logic_error("LaserScan frontend callback invoked before startup completed");
    }
    if (!scan) {
      host_->reportDropped(
        diagnostic_msgs::msg::DiagnosticStatus::WARN,
        "malformed LaserScan",
        FrameOutcome::dropped(
          FrameFailureReason::NullInput,
          FrameDiagnosticPolicy::Deferred));
      return;
    }

    const TimestampCheck timestamp = timestamp_guard_->check(
      scan->header, host_->now());
    if (!timestamp.usable()) {
      host_->reportDropped(
        diagnostic_msgs::msg::DiagnosticStatus::WARN,
        timestamp.message,
        FrameOutcome::dropped(
          FrameFailureReason::TimestampRejected,
          FrameDiagnosticPolicy::Deferred));
      return;
    }

    // The adapter preserves beam indices and constructs the projected cloud.
    const auto started = std::chrono::steady_clock::now();
    const LaserScanFrameResult result = frame_adapter_->processMessage(*scan);
    const double processing_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - started).count();

    if (!result.outcome.hasOutput()) {
      host_->reportDropped(
        diagnostic_msgs::msg::DiagnosticStatus::WARN,
        result.message,
        result.outcome);
      if (result.outcome.requestsImmediateDiagnosticUpdate()) {
        auto & node = *host_;
        RCLCPP_WARN_THROTTLE(
          node.get_logger(), *node.get_clock(), 2000, "%s", result.message.c_str());
      }
      return;
    }

    // Missing model/TF state must never leak raw data onto filtered topics.
    if (result.outcome.disposition == FrameDisposition::FailOpen || result.stats.passthrough) {
      host_->reportDropped(
        diagnostic_msgs::msg::DiagnosticStatus::WARN,
        "required TF/model state unavailable; filtered outputs suppressed",
        FrameOutcome::dropped(FrameFailureReason::RequiredStateUnavailable));
      auto & node = *host_;
      RCLCPP_WARN_THROTTLE(
        node.get_logger(), *node.get_clock(), 2000,
        "Required TF/model state incomplete; dropping scan instead of publishing unfiltered data.");
      return;
    }

    scan_pub_->publish(result.scan);
    cloud_pub_->publish(result.filtered_cloud);
    host_->reportPublished(
      result.outcome, result.stats, timestamp.age_sec, processing_ms, result.message);
  } catch (const std::exception & exception) {
    recordCallbackFailure(exception.what());
  } catch (...) {
    recordCallbackFailure("unknown exception");
  }
}

void LaserScanFrontend::recordCallbackFailure(const char * const message) noexcept
{
  const char * const safe_message = message ? message : "unknown exception";
  try {
    if (host_) {
      host_->reportDropped(
        diagnostic_msgs::msg::DiagnosticStatus::ERROR,
        std::string("LaserScan callback failed: ") + safe_message,
        FrameOutcome::dropped(FrameFailureReason::CallbackException));
    }
  } catch (...) {
  }
  try {
    if (host_) {
      RCLCPP_ERROR(
        host_->get_logger(),
        "LaserScan callback failed: %s", safe_message);
    }
  } catch (...) {
  }
}

}  // namespace

std::unique_ptr<FilterFrontend> makeLaserScanFrontend()
{
  return std::make_unique<LaserScanFrontend>();
}

}  // namespace robot_self_filter_ros
