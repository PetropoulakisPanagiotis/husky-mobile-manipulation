// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#ifndef ROBOT_SELF_FILTER_PIPELINE_PIPELINE_SELF_FILTER_FRAME_PIPELINE_H_
#define ROBOT_SELF_FILTER_PIPELINE_PIPELINE_SELF_FILTER_FRAME_PIPELINE_H_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <pcl/point_cloud.h>
#include <tf2/LinearMath/Transform.h>

#include "hsky_self_filtering_core/model/collision_body.h"
#include "hsky_self_filtering_core/algorithms/filter_config.h"
#include "hsky_self_filtering_core/algorithms/mask_filter.h"
#include "hsky_self_filtering_core/algorithms/check_group.h"
#include "hsky_self_filtering_core/algorithms/filter_execution_stats.h"
#include "hsky_self_filtering_core/algorithms/frame_info.h"
#include "hsky_self_filtering_core/algorithms/transform_provider.h"

namespace robot_self_filter_pipeline
{

enum class SelfFilterFrameStatus
{
  Filtered,
  Passthrough,
  Error,
};

enum class SelfFilterFrameError
{
  None,
  InvalidInput,
  CanonicalFrameTransformUnavailable,
  CanonicalFrameTransformException,
  MaskFallback,
  MaskFilterFailure,
  MaskFilterException,
  MaskContractViolation,
};

template<typename PointT>
struct SelfFilterFrameInput
{
  using Cloud = pcl::PointCloud<PointT>;

  FrameHeader frame_header;
  Cloud cloud;
};

/**
 * \brief Transport-independent result of one canonical self-filter frame.
 *
 * filtered_cloud and cloud_header always describe the same coordinate frame.
 * keep_mask remains aligned one-for-one with the input cloud. Passthrough means
 * no safe mask is available; production frontends withhold public filtered
 * outputs until the required TF and model state are ready.
 */
template<typename PointT>
struct SelfFilterFrameResult
{
  using Cloud = pcl::PointCloud<PointT>;
  SelfFilterFrameStatus status = SelfFilterFrameStatus::Error;
  SelfFilterFrameError error = SelfFilterFrameError::None;
  std::string message;
  FrameHeader cloud_header;
  tf2::Transform source_to_filter = tf2::Transform::getIdentity();
  Cloud filtered_cloud;
  std::vector<std::uint8_t> keep_mask;
  FilterExecutionStats stats;
  std::vector<BodyPoseView> pose_views;

  bool filtered() const {return status == SelfFilterFrameStatus::Filtered;}
  bool passthrough() const {return status == SelfFilterFrameStatus::Passthrough;}
};

/**
 * \brief Canonical-frame robot filtering shared by transport frontends.
 *
 * Input points are first transformed into filter_frame without changing their
 * layout, order, or non-XYZ fields. The mask filter therefore produces a mask
 * aligned one-for-one with the input cloud and writes organized zero slots in
 * the final output frame. Source-record reconstruction belongs to the transport
 * adapter. Obstacle cleanup is a separate post-fusion pipeline. This pipeline
 * is stateful and not safe for concurrent calls.
 * ConfigManager or the caller validates filter_frame and filter_config before
 * construction; each input frame and its runtime contracts are checked here.
 */
template<typename PointT>
class SelfFilterFramePipeline
{
public:
  using Cloud = pcl::PointCloud<PointT>;
  using Input = SelfFilterFrameInput<PointT>;
  using Result = SelfFilterFrameResult<PointT>;

  SelfFilterFramePipeline(
    robot_self_filter_model::CollisionBodies collision_bodies,
    const FilterConfig & filter_config,
    std::string filter_frame,
    const TransformProvider & transform_provider,
    std::unique_ptr<robot_self_filter_model::VisualRayModel> visual_model = nullptr);

  Result processFrame(const Input & input);

private:
  Result errorResult(SelfFilterFrameError error, const std::string & message) const;

  Result canonicalTransformPassthrough(const Input & input) const;

  void initializePassthroughStats(
    std::size_t point_count,
    FilterExecutionStats & stats) const;

  static Cloud transformPreservingLayout(
    const Cloud & input_cloud,
    const tf2::Transform & transform);

  bool maskContractValid(std::size_t input_size, const Result & result) const;

  std::string filter_frame_;
  std::size_t configured_units_;
  const TransformProvider & transform_provider_;
  MaskFilter<PointT> mask_filter_;
};

template<typename PointT>
SelfFilterFramePipeline<PointT>::SelfFilterFramePipeline(
  robot_self_filter_model::CollisionBodies collision_bodies,
  const FilterConfig & filter_config,
  std::string filter_frame,
  const TransformProvider & transform_provider,
  std::unique_ptr<robot_self_filter_model::VisualRayModel> visual_model)
: filter_frame_(std::move(filter_frame)),
  configured_units_(collision_bodies.size()),
  transform_provider_(transform_provider),
  mask_filter_(std::move(collision_bodies), filter_config, transform_provider,
    std::move(visual_model))
{
}

template<typename PointT>
typename SelfFilterFramePipeline<PointT>::Result SelfFilterFramePipeline<PointT>::processFrame(
  const Input & input)
{
  if (input.frame_header.frame_id.empty()) {
    return errorResult(
      SelfFilterFrameError::InvalidInput,
      "Self-filter frame input frame must not be empty");
  }
  Result result;
  result.cloud_header = input.frame_header;
  Cloud canonical_cloud;
  tf2::Transform source_to_filter = tf2::Transform::getIdentity();
  try {
    if (input.frame_header.frame_id != filter_frame_ &&
      !transform_provider_.lookupTransform(
        filter_frame_, input.frame_header.frame_id,
        input.frame_header.time_stamp, source_to_filter))
    {
      return canonicalTransformPassthrough(input);
    }
    canonical_cloud = transformPreservingLayout(input.cloud, source_to_filter);
  } catch (const std::exception &) {
    return errorResult(
      SelfFilterFrameError::CanonicalFrameTransformException,
      "Self-filter frame canonical transform threw an exception");
  } catch (...) {
    return errorResult(
      SelfFilterFrameError::CanonicalFrameTransformException,
      "Self-filter frame canonical transform threw an unknown exception");
  }

  result.source_to_filter = source_to_filter;
  result.cloud_header.frame_id = filter_frame_;
  canonical_cloud.header.frame_id = filter_frame_;
  bool filter_success = false;
  try {
    filter_success = mask_filter_.processFilter(
      result.cloud_header,
      canonical_cloud,
      result.filtered_cloud,
      nullptr,
      &result.stats,
      &result.pose_views,
      &result.keep_mask,
      &input.cloud,
      source_to_filter);
  } catch (const std::exception &) {
    return errorResult(
      SelfFilterFrameError::MaskFilterException,
      "Mask filter threw an exception");
  } catch (...) {
    return errorResult(
      SelfFilterFrameError::MaskFilterException,
      "Mask filter threw an unknown exception");
  }

  if (!filter_success) {
    result.status = SelfFilterFrameStatus::Error;
    result.error = SelfFilterFrameError::MaskFilterFailure;
    result.message = "Mask filter failed";
    return result;
  }
  if (!maskContractValid(input.cloud.points.size(), result)) {
    result.status = SelfFilterFrameStatus::Error;
    result.error = SelfFilterFrameError::MaskContractViolation;
    result.message = "Mask filter returned an inconsistent mask or cloud layout";
    return result;
  }
  if (result.stats.passthrough) {
    result.status = SelfFilterFrameStatus::Passthrough;
    result.error = SelfFilterFrameError::MaskFallback;
    result.message = "Mask filter requires passthrough";
    return result;
  }

  result.status = SelfFilterFrameStatus::Filtered;
  result.error = SelfFilterFrameError::None;
  result.message = "filter output healthy";
  return result;
}

template<typename PointT>
typename SelfFilterFramePipeline<PointT>::Result SelfFilterFramePipeline<PointT>::errorResult(
  SelfFilterFrameError error,
  const std::string & message) const
{
  Result result;
  result.status = SelfFilterFrameStatus::Error;
  result.error = error;
  result.message = message;
  return result;
}

template<typename PointT>
typename SelfFilterFramePipeline<PointT>::Result
SelfFilterFramePipeline<PointT>::canonicalTransformPassthrough(const Input & input) const
{
  Result result;
  result.status = SelfFilterFrameStatus::Passthrough;
  result.error = SelfFilterFrameError::CanonicalFrameTransformUnavailable;
  result.message = "Required canonical frame transform is unavailable";
  result.cloud_header = input.frame_header;
  result.filtered_cloud = input.cloud;
  result.keep_mask.assign(input.cloud.points.size(), std::uint8_t {1});
  initializePassthroughStats(input.cloud.points.size(), result.stats);
  result.stats.fallback_reason = MaskFallbackReason::OutputFrameTfLookupFailed;
  return result;
}

template<typename PointT>
void SelfFilterFramePipeline<PointT>::initializePassthroughStats(
  std::size_t point_count,
  FilterExecutionStats & stats) const
{
  stats = FilterExecutionStats {};
  const auto & filter_config = mask_filter_.getConfig();
  stats.requested_mode = filter_config.mode;
  stats.executed_mode = stats.requested_mode;
  stats.configured_units = configured_units_;
  stats.input_points = point_count;
  stats.output_points = point_count;
  stats.mask_outside = point_count;
  stats.kept_points = point_count;
  stats.passthrough = true;
}

template<typename PointT>
typename SelfFilterFramePipeline<PointT>::Cloud
SelfFilterFramePipeline<PointT>::transformPreservingLayout(
  const Cloud & input_cloud,
  const tf2::Transform & transform)
{
  Cloud output = input_cloud;
  bool dense = input_cloud.is_dense;
  const float nan = std::numeric_limits<float>::quiet_NaN();
  for (PointT & point : output.points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      dense = false;
      continue;
    }
    const tf2::Vector3 transformed = transform * tf2::Vector3(point.x, point.y, point.z);
    if (!std::isfinite(transformed.x()) || !std::isfinite(transformed.y()) ||
      !std::isfinite(transformed.z()))
    {
      point.x = nan;
      point.y = nan;
      point.z = nan;
      dense = false;
      continue;
    }
    point.x = static_cast<float>(transformed.x());
    point.y = static_cast<float>(transformed.y());
    point.z = static_cast<float>(transformed.z());
  }
  output.is_dense = dense;
  return output;
}

template<typename PointT>
bool SelfFilterFramePipeline<PointT>::maskContractValid(
  std::size_t input_size,
  const Result & result) const
{
  if (result.keep_mask.size() != input_size) {
    return false;
  }
  if (!std::all_of(
      result.keep_mask.begin(), result.keep_mask.end(), [](const std::uint8_t value) {
        return value == std::uint8_t {0} || value == std::uint8_t {1};
      }))
  {
    return false;
  }
  const auto & filter_config = mask_filter_.getConfig();
  if (filter_config.keep_organized) {
    return result.filtered_cloud.points.size() == input_size;
  }
  const std::size_t expected_size = static_cast<std::size_t>(std::count(
      result.keep_mask.begin(), result.keep_mask.end(), std::uint8_t {1}));
  return result.filtered_cloud.points.size() == expected_size;
}

}  // namespace robot_self_filter_pipeline

#endif  // ROBOT_SELF_FILTER_PIPELINE_PIPELINE_SELF_FILTER_FRAME_PIPELINE_H_
