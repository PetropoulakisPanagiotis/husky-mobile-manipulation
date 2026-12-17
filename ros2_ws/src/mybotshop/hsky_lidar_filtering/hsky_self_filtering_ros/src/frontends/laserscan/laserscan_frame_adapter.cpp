// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#include "frontends/laserscan/laserscan_frame_adapter.hpp"
#include "frontends/laserscan/laser_projection.hpp"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/exceptions.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <laser_geometry/laser_geometry.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "hsky_self_filtering_core/algorithms/frame_info.h"
#include "hsky_self_filtering_core/pipeline/self_filter_frame_pipeline.h"

namespace robot_self_filter_ros
{
namespace
{

std::string normalizeFrame(std::string frame)
{
  while (!frame.empty() && frame.front() == '/') {
    frame.erase(frame.begin());
  }
  return frame;
}

std::string passthroughMessage(
  const robot_self_filter_pipeline::SelfFilterFrameError error,
  const robot_self_filter_pipeline::MaskFallbackReason reason)
{
  using robot_self_filter_pipeline::MaskFallbackReason;
  if (error ==
    robot_self_filter_pipeline::SelfFilterFrameError::CanonicalFrameTransformUnavailable)
  {
    return "required input-to-filter TF unavailable; scan suppressed";
  }
  if (reason == MaskFallbackReason::SensorTfLookupFailed) {
    return "required sensor TF unavailable; scan suppressed";
  }
  if (reason == MaskFallbackReason::IncompleteTransforms) {
    return "required model TF unavailable; scan suppressed";
  }
  return "required self-filter state unavailable; scan suppressed";
}

class LaserGeometryProjection final : public LaserScanProjection
{
public:
  void projectLaser(
    const sensor_msgs::msg::LaserScan & scan,
    sensor_msgs::msg::PointCloud2 & cloud,
    const double range_cutoff,
    const int channel_options) override
  {
    projector_.projectLaser(scan, cloud, range_cutoff, channel_options);
  }

  void transformLaserScanToPointCloud(
    const std::string & target_frame,
    const sensor_msgs::msg::LaserScan & scan,
    sensor_msgs::msg::PointCloud2 & cloud,
    tf2::BufferCore & tf_buffer,
    const double range_cutoff,
    const int channel_options) override
  {
    projector_.transformLaserScanToPointCloud(
      target_frame, scan, cloud, tf_buffer, range_cutoff, channel_options);
  }

private:
  laser_geometry::LaserProjection projector_;
};

class LaserScanFrameAdapterImpl final : public LaserScanFrameAdapter
{
public:
  using PointT = pcl::PointXYZ;
  using Cloud = pcl::PointCloud<PointT>;
  using FramePipeline = robot_self_filter_pipeline::SelfFilterFramePipeline<PointT>;

  LaserScanFrameAdapterImpl(
    const LaserScanFrameConfig & config,
    tf2_ros::Buffer & tf_buffer,
    rcl_clock_type_t clock_type,
    robot_self_filter_model::CollisionBodies collision_bodies,
    const robot_self_filter_pipeline::FilterConfig & filter_config,
    const robot_self_filter_pipeline::TransformProvider & transform_provider,
    std::unique_ptr<LaserScanProjection> projection);

  LaserScanFrameResult processMessage(
    const sensor_msgs::msg::LaserScan & scan) override;

private:
  struct ProjectedScan
  {
    Cloud cloud;
    std::vector<std::size_t> beam_indices;
  };

  static bool structurallyValid(const sensor_msgs::msg::LaserScan & scan);
  static double rangeCutoff(const sensor_msgs::msg::LaserScan & scan);
  static sensor_msgs::msg::LaserScan keepBeams(
    const sensor_msgs::msg::LaserScan & input,
    const std::vector<std::size_t> & surviving_beams);
  static std::vector<std::size_t> filterBeamIndices(
    const std::vector<std::size_t> & beam_indices,
    const std::vector<std::uint8_t> & keep_mask,
    std::size_t filtered_point_count);

  tf2::Transform lookupTransform(
    const std::string & target,
    const std::string & source,
    const rclcpp::Time & stamp) const;
  ProjectedScan projectInScanFrame(const sensor_msgs::msg::LaserScan & scan);
  Cloud projectMotionCompensated(const sensor_msgs::msg::LaserScan & filtered_scan);
  sensor_msgs::msg::PointCloud2 makeFilteredCloudMessage(
    const sensor_msgs::msg::LaserScan & scan,
    const Cloud & cloud) const;
  LaserScanFrameResult failOpen(
    std::size_t projected_points,
    const std::string & reason,
    FrameFailureReason failure_reason,
    const robot_self_filter_pipeline::FilterExecutionStats * stats = nullptr,
    robot_self_filter_pipeline::MaskFallbackReason fallback_reason =
    robot_self_filter_pipeline::MaskFallbackReason::None);

  LaserScanFrameConfig config_;
  tf2_ros::Buffer & tf_buffer_;
  rcl_clock_type_t clock_type_;
  std::size_t configured_bodies_;
  FramePipeline frame_pipeline_;
  std::unique_ptr<LaserScanProjection> laser_projection_;
};

LaserScanFrameAdapterImpl::LaserScanFrameAdapterImpl(
  const LaserScanFrameConfig & config,
  tf2_ros::Buffer & tf_buffer,
  const rcl_clock_type_t clock_type,
  robot_self_filter_model::CollisionBodies collision_bodies,
  const robot_self_filter_pipeline::FilterConfig & filter_config,
  const robot_self_filter_pipeline::TransformProvider & transform_provider,
  std::unique_ptr<LaserScanProjection> projection)
: config_(config),
  tf_buffer_(tf_buffer),
  clock_type_(clock_type),
  configured_bodies_(collision_bodies.size()),
  frame_pipeline_(
    std::move(collision_bodies), filter_config, config_.filter_frame,
    transform_provider),
  laser_projection_(std::move(projection))
{
  if (!laser_projection_) {
    throw std::invalid_argument("LaserScan projection must not be null");
  }
}

bool LaserScanFrameAdapterImpl::structurallyValid(const sensor_msgs::msg::LaserScan & scan)
{
  return !scan.header.frame_id.empty() && !scan.ranges.empty() &&
         std::isfinite(scan.angle_min) && std::isfinite(scan.angle_max) &&
         std::isfinite(scan.angle_increment) && scan.angle_increment != 0.0F &&
         std::isfinite(scan.range_min) && std::isfinite(scan.range_max) &&
         scan.range_min >= 0.0F && scan.range_max > scan.range_min;
}

double LaserScanFrameAdapterImpl::rangeCutoff(const sensor_msgs::msg::LaserScan & scan)
{
  return std::nextafter(
    static_cast<double>(scan.range_max), std::numeric_limits<double>::infinity());
}

sensor_msgs::msg::LaserScan LaserScanFrameAdapterImpl::keepBeams(
  const sensor_msgs::msg::LaserScan & input,
  const std::vector<std::size_t> & surviving_beams)
{
  sensor_msgs::msg::LaserScan output = input;
  const bool valid_intensities = output.intensities.size() == output.ranges.size();
  std::fill(
    output.ranges.begin(), output.ranges.end(),
    std::numeric_limits<float>::infinity());
  if (valid_intensities) {
    std::fill(output.intensities.begin(), output.intensities.end(), 0.0F);
  } else if (!output.intensities.empty()) {
    output.intensities.clear();
  }
  for (const std::size_t beam : surviving_beams) {
    if (beam >= output.ranges.size()) {
      throw std::runtime_error(
              "Self-filter frame pipeline returned an out-of-range LaserScan beam index");
    }
    output.ranges[beam] = input.ranges[beam];
    if (valid_intensities) {
      output.intensities[beam] = input.intensities[beam];
    }
  }
  return output;
}

std::vector<std::size_t> LaserScanFrameAdapterImpl::filterBeamIndices(
  const std::vector<std::size_t> & beam_indices,
  const std::vector<std::uint8_t> & keep_mask,
  const std::size_t filtered_point_count)
{
  if (beam_indices.size() != keep_mask.size()) {
    throw std::runtime_error(
            "Self-filter mask does not match the LaserScan projection");
  }

  std::vector<std::size_t> filtered_beams;
  filtered_beams.reserve(filtered_point_count);
  for (std::size_t index = 0U; index < keep_mask.size(); ++index) {
    if (keep_mask[index] == std::uint8_t {1}) {
      filtered_beams.push_back(beam_indices[index]);
    }
  }
  if (filtered_beams.size() != filtered_point_count) {
    throw std::runtime_error(
            "Self-filter compact cloud does not match its keep mask");
  }
  return filtered_beams;
}

tf2::Transform LaserScanFrameAdapterImpl::lookupTransform(
  const std::string & target,
  const std::string & source,
  const rclcpp::Time & stamp) const
{
  const std::string normalized_target = normalizeFrame(target);
  const std::string normalized_source = normalizeFrame(source);
  if (normalized_target == normalized_source) {
    return tf2::Transform::getIdentity();
  }
  const auto transform_message = tf_buffer_.lookupTransform(
    normalized_target, normalized_source, stamp,
    rclcpp::Duration::from_nanoseconds(config_.tf_timeout.count()));
  tf2::Transform transform;
  tf2::fromMsg(transform_message.transform, transform);
  return transform;
}

LaserScanFrameAdapterImpl::ProjectedScan LaserScanFrameAdapterImpl::projectInScanFrame(
  const sensor_msgs::msg::LaserScan & scan)
{
  sensor_msgs::msg::PointCloud2 projected;
  laser_projection_->projectLaser(
    scan, projected, rangeCutoff(scan), laser_geometry::channel_option::Index);

  ProjectedScan result;
  const std::size_t projected_size =
    static_cast<std::size_t>(projected.width) * projected.height;
  result.cloud.points.reserve(projected_size);
  result.beam_indices.reserve(projected_size);
  sensor_msgs::PointCloud2ConstIterator<float> x(projected, "x");
  sensor_msgs::PointCloud2ConstIterator<float> y(projected, "y");
  sensor_msgs::PointCloud2ConstIterator<float> z(projected, "z");
  sensor_msgs::PointCloud2ConstIterator<std::int32_t> index(projected, "index");
  for (; x != x.end(); ++x, ++y, ++z, ++index) {
    if (*index < 0 || static_cast<std::size_t>(*index) >= scan.ranges.size()) {
      throw std::runtime_error("LaserScan projection returned an invalid beam index");
    }
    if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z)) {
      throw std::runtime_error("LaserScan projection returned a non-finite point");
    }
    result.cloud.points.emplace_back(
      *x, *y, *z);
    result.beam_indices.push_back(static_cast<std::size_t>(*index));
  }
  result.cloud.width = static_cast<std::uint32_t>(result.cloud.points.size());
  result.cloud.height = 1U;
  result.cloud.is_dense = true;
  return result;
}

LaserScanFrameAdapterImpl::Cloud LaserScanFrameAdapterImpl::projectMotionCompensated(
  const sensor_msgs::msg::LaserScan & filtered_scan)
{
  if (filtered_scan.ranges.size() < 2U || !std::isfinite(filtered_scan.time_increment) ||
    filtered_scan.time_increment <= 0.0F)
  {
    throw std::runtime_error("Motion compensation requires a valid time_increment");
  }

  sensor_msgs::msg::LaserScan canonical_scan = filtered_scan;
  canonical_scan.header.frame_id = normalizeFrame(canonical_scan.header.frame_id);
  const rclcpp::Time start(canonical_scan.header.stamp, clock_type_);
  const rclcpp::Time end = start + rclcpp::Duration::from_seconds(
    static_cast<double>(canonical_scan.ranges.size() - 1U) *
    canonical_scan.time_increment);
  // Fail before laser_geometry starts if either end of the scan is unavailable.
  (void)lookupTransform(config_.fixed_frame, canonical_scan.header.frame_id, start);
  (void)lookupTransform(config_.fixed_frame, canonical_scan.header.frame_id, end);

  sensor_msgs::msg::PointCloud2 fixed_message;
  laser_projection_->transformLaserScanToPointCloud(
    config_.fixed_frame, canonical_scan, fixed_message, tf_buffer_,
    rangeCutoff(canonical_scan), laser_geometry::channel_option::None);
  Cloud fixed_cloud;
  pcl::fromROSMsg(fixed_message, fixed_cloud);
  const tf2::Transform fixed_to_filter = lookupTransform(
    config_.filter_frame, config_.fixed_frame, start);

  Cloud output;
  output.points.reserve(fixed_cloud.points.size());
  for (const auto & point : fixed_cloud.points) {
    const tf2::Vector3 transformed = fixed_to_filter *
      tf2::Vector3(point.x, point.y, point.z);
    if (std::isfinite(transformed.x()) && std::isfinite(transformed.y()) &&
      std::isfinite(transformed.z()))
    {
      output.points.emplace_back(
        static_cast<float>(transformed.x()),
        static_cast<float>(transformed.y()),
        static_cast<float>(transformed.z()));
    }
  }
  output.width = static_cast<std::uint32_t>(output.points.size());
  output.height = 1U;
  output.is_dense = true;
  return output;
}

sensor_msgs::msg::PointCloud2 LaserScanFrameAdapterImpl::makeFilteredCloudMessage(
  const sensor_msgs::msg::LaserScan & scan,
  const Cloud & cloud) const
{
  sensor_msgs::msg::PointCloud2 output;
  pcl::toROSMsg(cloud, output);
  output.header = scan.header;
  output.header.frame_id = config_.filter_frame;
  return output;
}

LaserScanFrameResult LaserScanFrameAdapterImpl::failOpen(
  std::size_t projected_points,
  const std::string & reason,
  const FrameFailureReason failure_reason,
  const robot_self_filter_pipeline::FilterExecutionStats * stats,
  const robot_self_filter_pipeline::MaskFallbackReason fallback_reason)
{
  LaserScanFrameResult result;
  result.outcome = FrameOutcome::failOpen(failure_reason);
  result.message = reason;
  if (stats) {
    result.stats = *stats;
  } else {
    result.stats.input_points = projected_points;
    result.stats.output_points = result.stats.input_points;
  }
  result.stats.configured_units = configured_bodies_;
  result.stats.passthrough = true;
  if (fallback_reason != robot_self_filter_pipeline::MaskFallbackReason::None &&
    result.stats.fallback_reason == robot_self_filter_pipeline::MaskFallbackReason::None)
  {
    result.stats.fallback_reason = fallback_reason;
  }
  return result;
}

LaserScanFrameResult LaserScanFrameAdapterImpl::processMessage(
  const sensor_msgs::msg::LaserScan & scan)
{
  LaserScanFrameResult result;
  if (!structurallyValid(scan)) {
    result.outcome = FrameOutcome::dropped(
      FrameFailureReason::MalformedInput,
      FrameDiagnosticPolicy::Deferred);
    result.message = "malformed LaserScan";
    return result;
  }

  ProjectedScan projected;
  robot_self_filter_pipeline::FilterExecutionStats latest_frame_stats;
  bool has_frame_stats = false;
  try {
    // Cache the raw scan-frame cloud once.  Every fail-open path below moves
    // this exact projection into the result instead of invoking laser_geometry
    // while already handling another failure.
    projected = projectInScanFrame(scan);
  } catch (const std::exception & exception) {
    result.outcome = FrameOutcome::dropped(FrameFailureReason::ProjectionFailed);
    result.message = std::string("LaserScan projection failed: ") + exception.what();
    return result;
  } catch (...) {
    result.outcome = FrameOutcome::dropped(FrameFailureReason::ProjectionFailed);
    result.message = "LaserScan projection failed with an unknown exception";
    return result;
  }

  try {
    robot_self_filter_pipeline::SelfFilterFrameInput<PointT> frame_input;
    frame_input.frame_header.frame_id = normalizeFrame(scan.header.frame_id);
    frame_input.frame_header.time_stamp.sec = scan.header.stamp.sec;
    frame_input.frame_header.time_stamp.nanosec = scan.header.stamp.nanosec;
    frame_input.cloud = std::move(projected.cloud);
    frame_input.cloud.header.frame_id = frame_input.frame_header.frame_id;
    auto frame_result = frame_pipeline_.processFrame(frame_input);
    latest_frame_stats = frame_result.stats;
    has_frame_stats = true;
    if (frame_result.status == robot_self_filter_pipeline::SelfFilterFrameStatus::Error) {
      result.outcome = FrameOutcome::dropped(FrameFailureReason::PipelineFailed);
      result.stats = frame_result.stats;
      result.message = frame_result.message;
      return result;
    }
    if (frame_result.status == robot_self_filter_pipeline::SelfFilterFrameStatus::Passthrough) {
      auto fallback = failOpen(
        projected.beam_indices.size(),
        passthroughMessage(frame_result.error, frame_result.stats.fallback_reason),
        FrameFailureReason::RequiredStateUnavailable,
        &frame_result.stats);
      return fallback;
    }

    const auto filtered_beams = filterBeamIndices(
      projected.beam_indices, frame_result.keep_mask,
      frame_result.filtered_cloud.points.size());
    auto filtered_scan = keepBeams(scan, filtered_beams);
    Cloud filtered_cloud = config_.motion_compensation_enabled ?
      projectMotionCompensated(filtered_scan) : std::move(frame_result.filtered_cloud);

    result.outcome = FrameOutcome::filtered();
    result.filtered_cloud = makeFilteredCloudMessage(filtered_scan, filtered_cloud);
    result.scan = std::move(filtered_scan);
    result.stats = frame_result.stats;
    result.message = "filter output healthy";
    return result;
  } catch (const tf2::TransformException & exception) {
    auto fallback = failOpen(
      projected.beam_indices.size(),
      std::string("required TF unavailable: ") + exception.what(),
      FrameFailureReason::TransformUnavailable,
      has_frame_stats ? &latest_frame_stats : nullptr,
      robot_self_filter_pipeline::MaskFallbackReason::OutputFrameTfLookupFailed);
    return fallback;
  } catch (const std::exception & exception) {
    result.outcome = FrameOutcome::dropped(FrameFailureReason::UnexpectedException);
    result.message = exception.what();
    return result;
  } catch (...) {
    result.outcome = FrameOutcome::dropped(FrameFailureReason::UnexpectedException);
    result.message = "LaserScan processing failed with an unknown exception";
    return result;
  }
}

}  // namespace

std::unique_ptr<LaserScanFrameAdapter> createLaserScanFrameAdapter(
  const LaserScanFrameConfig & config,
  tf2_ros::Buffer & tf_buffer,
  const rcl_clock_type_t clock_type,
  robot_self_filter_model::CollisionBodies collision_bodies,
  const robot_self_filter_pipeline::FilterConfig & filter_config,
  const robot_self_filter_pipeline::TransformProvider & transform_provider)
{
  return std::make_unique<LaserScanFrameAdapterImpl>(
    config, tf_buffer, clock_type, std::move(collision_bodies), filter_config,
    transform_provider, std::make_unique<LaserGeometryProjection>());
}

std::unique_ptr<LaserScanFrameAdapter> createLaserScanFrameAdapter(
  const LaserScanFrameConfig & config,
  tf2_ros::Buffer & tf_buffer,
  const rcl_clock_type_t clock_type,
  robot_self_filter_model::CollisionBodies collision_bodies,
  const robot_self_filter_pipeline::FilterConfig & filter_config,
  const robot_self_filter_pipeline::TransformProvider & transform_provider,
  std::unique_ptr<LaserScanProjection> projection)
{
  return std::make_unique<LaserScanFrameAdapterImpl>(
    config, tf_buffer, clock_type, std::move(collision_bodies), filter_config,
    transform_provider, std::move(projection));
}

}  // namespace robot_self_filter_ros
