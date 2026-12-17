// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#include "frontends/filter_frontend.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "common/config/config_manager.hpp"
#include "common/health/timestamp_guard.hpp"
#include "frontends/pointcloud/pointcloud_frame_adapter.hpp"
#include "node/self_filter_node_host.hpp"

namespace robot_self_filter_ros
{
namespace
{

/**
 * \brief PointCloud2 ROS I/O and processing policy hosted by SelfFilterNodeHost.
 *
 * The concrete frontend is private to this translation unit. Users construct it
 * through makePointCloudFrontend() and depend only on FilterFrontend.
 */
class PointCloudFrontend final : public FilterFrontend
{
public:
  const FrontendDescriptor & descriptor() const override;

  void start(
    SelfFilterNodeHost & host,
    const LoadedParameters & parameters,
    robot_self_filter_model::CollisionBodies collision_bodies) override;

private:
  void cloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr input_cloud) noexcept;
  void recordCallbackFailure(const char * message) noexcept;
  void logStartupConfiguration(
    std::size_t configured_bodies,
    const std::string & model_source,
    const FrontendRuntimeConfig & runtime_config,
    const PointCloudFrontendConfig & config,
    const robot_self_filter_pipeline::FilterConfig & filter_config) const;
  void logVerboseFrame(
    const sensor_msgs::msg::PointCloud2 & input_cloud,
    const robot_self_filter_pipeline::FilterExecutionStats & stats) const;

  // The owning host outlives this frontend, its subscriptions and its adapter.
  SelfFilterNodeHost * host_ = nullptr;
  bool verbose_ = false;
  std::unique_ptr<PointCloudFrameAdapter> frame_adapter_;
  std::unique_ptr<TimestampGuard> timestamp_guard_;

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr downsampled_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr filtered_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
};

std::string firstValidSampleToString(
  const std::array<robot_self_filter_pipeline::FilterExecutionStats::PointSample, 3> & samples)
{
  for (const auto & sample : samples) {
    if (!sample.valid) {
      continue;
    }
    std::ostringstream stream;
    stream << "(" << sample.x << "," << sample.y << "," << sample.z << ")";
    return stream.str();
  }
  return "none";
}

const FrontendDescriptor & PointCloudFrontend::descriptor() const
{
  static const FrontendDescriptor descriptor{
    FrontendKind::PointCloud,
    "pointcloud_self_filter",
    "hsky_pointcloud_self_filter",
    "PointCloud self filter"};
  return descriptor;
}

void PointCloudFrontend::start(
  SelfFilterNodeHost & host,
  const LoadedParameters & parameters,
  robot_self_filter_model::CollisionBodies collision_bodies)
{
  if (host_ != nullptr) {
    throw std::logic_error("PointCloud frontend can only be started once");
  }
  host_ = &host;
  const FrontendRuntimeConfig & runtime_config = parameters.runtime_config;
  const PointCloudFrontendConfig & config = parameters.pointcloud_config;
  const robot_self_filter_pipeline::FilterConfig & filter_config = parameters.filter_config;
  verbose_ = config.verbose;
  const std::size_t configured_bodies = collision_bodies.size();

  PointCloudFrameConfig frame_config;
  frame_config.filter_frame = runtime_config.filter_frame;
  frame_config.downsampling_enabled = config.downsampling_enabled;
  frame_config.downsampling_leaf_size = config.downsampling_leaf_size;
  frame_config.downsampling_min_points = config.downsampling_min_points;
  std::unique_ptr<robot_self_filter_model::VisualRayModel> visual_model;
  if (filter_config.visual_range_tolerance > 0.0) {
    visual_model = robot_self_filter_model::buildVisualRayModel(
      boost::get<robot_self_filter_model::UrdfModelSource>(parameters.model_source));
  }
  frame_adapter_ = createPointCloudFrameAdapter(
    config.point_type,
    std::move(collision_bodies),
    filter_config,
    frame_config,
    host.transformProvider(), std::move(visual_model));
  timestamp_guard_ = std::make_unique<TimestampGuard>(
    runtime_config.max_input_age_sec,
    runtime_config.max_future_skew_sec,
    "input cloud");

  rclcpp::Node & node = host;
  const rclcpp::QoS output_qos = host.outputQos();
  downsampled_pub_ = node.create_publisher<sensor_msgs::msg::PointCloud2>(
    config.downsampled_output_topic, output_qos);
  filtered_pub_ = node.create_publisher<sensor_msgs::msg::PointCloud2>(
    config.filtered_output_topic, output_qos);
  cloud_sub_ = node.create_subscription<sensor_msgs::msg::PointCloud2>(
    config.input_topic, rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr input_cloud) {
      cloudCallback(std::move(input_cloud));
    });

  logStartupConfiguration(
    configured_bodies,
    robot_self_filter_model::modelSourceName(parameters.model_source),
    runtime_config, config, filter_config);
  RCLCPP_INFO(
    node.get_logger(),
    "Self filter ready. Input: %s, Downsampled output: %s, Filtered output: %s",
    cloud_sub_->get_topic_name(),
    downsampled_pub_->get_topic_name(),
    filtered_pub_->get_topic_name());
}

void PointCloudFrontend::cloudCallback(
  sensor_msgs::msg::PointCloud2::ConstSharedPtr input_cloud) noexcept
{
  try {
    if (!host_ || !frame_adapter_ || !timestamp_guard_) {
      throw std::logic_error("PointCloud frontend callback invoked before startup completed");
    }
    if (!input_cloud) {
      host_->reportDropped(
        diagnostic_msgs::msg::DiagnosticStatus::WARN,
        "input cloud is null",
        FrameOutcome::dropped(FrameFailureReason::NullInput));
      return;
    }

    rclcpp::Node & node = *host_;
    const TimestampCheck timestamp = timestamp_guard_->check(input_cloud->header, node.now());
    if (!timestamp.usable()) {
      host_->reportDropped(
        diagnostic_msgs::msg::DiagnosticStatus::WARN,
        timestamp.message,
        FrameOutcome::dropped(FrameFailureReason::TimestampRejected));
      return;
    }

    // The adapter masks and reconstructs both outputs from this one input.
    const auto started = std::chrono::steady_clock::now();
    const PointCloudFrameResult result = frame_adapter_->processMessage(*input_cloud);
    const double processing_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - started).count();
    if (!result.outcome.hasOutput()) {
      host_->reportDropped(
        diagnostic_msgs::msg::DiagnosticStatus::WARN,
        result.message,
        result.outcome);
      RCLCPP_WARN_THROTTLE(
        node.get_logger(), *node.get_clock(), 5000,
        "Point cloud filtering failed (%s); dropping current frame.",
        result.message.c_str());
      return;
    }

    // Missing model/TF state must never leak raw data onto filtered topics.
    if (result.outcome.disposition == FrameDisposition::FailOpen || result.stats.passthrough) {
      host_->reportDropped(
        diagnostic_msgs::msg::DiagnosticStatus::WARN,
        "required TF/model state unavailable; filtered outputs suppressed",
        FrameOutcome::dropped(FrameFailureReason::RequiredStateUnavailable));
      RCLCPP_WARN_THROTTLE(
        node.get_logger(), *node.get_clock(), 2000,
        "Required TF/model state incomplete; dropping cloud instead of publishing unfiltered data.");
      return;
    }

    filtered_pub_->publish(result.points_filtered);
    downsampled_pub_->publish(result.points_downsampled);
    if (verbose_) {
      logVerboseFrame(*input_cloud, result.stats);
    }
    host_->reportPublished(
      result.outcome,
      result.stats,
      timestamp.age_sec,
      processing_ms,
      result.message);
  } catch (const std::exception & exception) {
    recordCallbackFailure(exception.what());
  } catch (...) {
    recordCallbackFailure("unknown exception");
  }
}

void PointCloudFrontend::recordCallbackFailure(const char * const message) noexcept
{
  const char * const detail = message ? message : "unknown exception";
  try {
    if (host_) {
      host_->reportDropped(
        diagnostic_msgs::msg::DiagnosticStatus::ERROR,
        std::string("PointCloud callback failed: ") + detail,
        FrameOutcome::dropped(FrameFailureReason::CallbackException));
    }
  } catch (...) {
  }
  try {
    if (host_) {
      RCLCPP_ERROR(
        host_->get_logger(),
        "PointCloud callback failed: %s", detail);
    }
  } catch (...) {
  }
}

void PointCloudFrontend::logStartupConfiguration(
  const std::size_t configured_bodies,
  const std::string & model_source,
  const FrontendRuntimeConfig & runtime_config,
  const PointCloudFrontendConfig & config,
  const robot_self_filter_pipeline::FilterConfig & filter_config) const
{
  const rclcpp::Logger logger = host_->get_logger();
  RCLCPP_INFO(
    logger,
    "PointCloud frontend: type=%s model=%s bodies=%zu filter_frame='%s' mask=%s "
    "keep_organized=%s removed=%s invert=%s",
    pointTypeName(config.point_type),
    model_source.c_str(),
    configured_bodies,
    runtime_config.filter_frame.c_str(),
    robot_self_filter_pipeline::filterModeName(filter_config.mode),
    filter_config.keep_organized ? "true" : "false",
    robot_self_filter_pipeline::removedPointPolicyName(filter_config.removed_point_policy),
    filter_config.invert ? "true" : "false");
  if (config.downsampling_enabled) {
    RCLCPP_INFO(
      logger, "Record-preserving downsampling: leaf=%g min_points=%zu",
      config.downsampling_leaf_size, config.downsampling_min_points);
  } else {
    RCLCPP_INFO(
      logger, "Downsampling disabled: publishing full Self-Filtered Cloud on both outputs");
  }
}

void PointCloudFrontend::logVerboseFrame(
  const sensor_msgs::msg::PointCloud2 & input_cloud,
  const robot_self_filter_pipeline::FilterExecutionStats & stats) const
{
  const std::string inside_sample = firstValidSampleToString(stats.inside_samples);
  const std::string shadow_sample = firstValidSampleToString(stats.shadow_samples);
  rclcpp::Node & node = *host_;
  RCLCPP_INFO_THROTTLE(
    node.get_logger(), *node.get_clock(), 1000,
    "self_filter.debug frame='%s' mode=%s->%s fallback=%s passthrough=%s "
    "units(active/configured)=%zu/%zu mask(out=%zu inside=%zu shadow=%zu visual=%zu) "
    "removed=%zu kept=%zu sample_inside=%s sample_shadow=%s",
    input_cloud.header.frame_id.c_str(),
    robot_self_filter_pipeline::filterModeName(stats.requested_mode),
    robot_self_filter_pipeline::filterModeName(stats.executed_mode),
    robot_self_filter_pipeline::maskFallbackReasonName(stats.fallback_reason),
    stats.passthrough ? "true" : "false",
    stats.active_units,
    stats.configured_units,
    stats.mask_outside,
    stats.mask_inside,
    stats.mask_shadow,
    stats.mask_visual_surface,
    stats.removed_points,
    stats.kept_points,
    inside_sample.c_str(),
    shadow_sample.c_str());
}

}  // namespace

std::unique_ptr<FilterFrontend> makePointCloudFrontend()
{
  return std::make_unique<PointCloudFrontend>();
}

}  // namespace robot_self_filter_ros
