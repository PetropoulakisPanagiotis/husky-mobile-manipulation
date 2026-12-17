// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#ifndef HSKY_LIDAR_FILTERING_CORE_ALGORITHMS_ROBOT_SELF_FILTER_MASK_FILTER_H_
#define HSKY_LIDAR_FILTERING_CORE_ALGORITHMS_ROBOT_SELF_FILTER_MASK_FILTER_H_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <utility>
#include <vector>

#include <pcl/point_cloud.h>

#include "hsky_self_filtering_core/algorithms/filter_config.h"
#include "hsky_self_filtering_core/algorithms/filter_mask_calculator.h"
#include "hsky_self_filtering_core/algorithms/check_group.h"
#include "hsky_self_filtering_core/algorithms/filter_execution_stats.h"
#include "hsky_self_filtering_core/algorithms/frame_info.h"
#include "hsky_self_filtering_core/algorithms/transform_provider.h"
#include "hsky_self_filtering_core/model/collision_body.h"
#include "hsky_self_filtering_core/model/visual_ray_model.h"

namespace robot_self_filter_pipeline
{

/**
 * \brief Applies the robot geometry mask to a typed cloud.
 *
 * The filter owns the mutable CheckGroup frame state and mask calculator, so
 * processFilter() calls are not thread-safe on the same instance. Input and output
 * clouds are in frame_header.frame_id; intersection mode resolves the sensor
 * frame into that same frame before classifying shadows.
 */
template<typename PointT>
class MaskFilter
{
public:
  using PointCloud = pcl::PointCloud<PointT>;

  MaskFilter(
    robot_self_filter_model::CollisionBodies collision_bodies,
    const FilterConfig & config,
    const TransformProvider & tf_provider,
    std::unique_ptr<robot_self_filter_model::VisualRayModel> visual_model = nullptr);

  /// Filters one cloud and optionally returns mask, stats, and body pose views.
  bool processFilter(
    const FrameHeader & frame_header,
    const PointCloud & input_cloud,
    PointCloud & output_cloud,
    std::vector<MaskState> * output_mask = nullptr,
    FilterExecutionStats * output_stats = nullptr,
    std::vector<BodyPoseView> * output_pose_views = nullptr,
    std::vector<uint8_t> * output_keep_mask = nullptr,
    const PointCloud * sensor_cloud = nullptr,
    const tf2::Transform & filter_T_sensor = tf2::Transform::getIdentity());

  const FilterConfig & getConfig() const {return config_;}

private:
  bool classifyVisualReturns(
    const FrameHeader & frame_header, const tf2::Transform & filter_T_sensor,
    const PointCloud & sensor_cloud, std::vector<MaskState> & mask);
  bool matchesVisualRange(const tf2::Transform & filter_T_sensor,
    const tf2::Vector3 & sensor_ray, double range) const;
  PointT makeBlankPoint() const;
  bool shouldKeepState(MaskState state) const;
  void applyMaskPolicy(
    const PointCloud & input_cloud,
    const std::vector<MaskState> & mask,
    PointCloud & output_cloud,
    FilterExecutionStats * output_stats,
    std::vector<uint8_t> & keep_mask);
  IntersectionFrameOptions resolveIntersectionFrameOptions(
    const FrameHeader & frame_header) const;

  FilterConfig config_;
  const TransformProvider & tf_provider_;
  CheckGroup check_group_;
  FilterMaskCalculator<PointT> mask_calculator_;
  std::unique_ptr<robot_self_filter_model::VisualRayModel> visual_model_;
};

template<typename PointT>
MaskFilter<PointT>::MaskFilter(
  robot_self_filter_model::CollisionBodies collision_bodies,
  const FilterConfig & config,
  const TransformProvider & tf_provider,
  std::unique_ptr<robot_self_filter_model::VisualRayModel> visual_model)
: config_(config),
  tf_provider_(tf_provider),
  check_group_(std::move(collision_bodies)),
  mask_calculator_(check_group_),
  visual_model_(std::move(visual_model))
{
}

template<typename PointT>
bool MaskFilter<PointT>::processFilter(
  const FrameHeader & frame_header,
  const PointCloud & input_cloud,
  PointCloud & output_cloud,
  std::vector<MaskState> * output_mask,
  FilterExecutionStats * output_stats,
  std::vector<BodyPoseView> * output_pose_views,
  std::vector<uint8_t> * output_keep_mask,
  const PointCloud * sensor_cloud,
  const tf2::Transform & filter_T_sensor)
{
  if (output_pose_views) {
    output_pose_views->clear();
  }

  // Frame state is rebuilt on every cloud so stale link transforms cannot leak
  // into the next mask calculation.
  check_group_.updateFromTransforms(
    frame_header.frame_id, frame_header.time_stamp, tf_provider_);

  if (output_stats) {
    *output_stats = FilterExecutionStats{};
    output_stats->requested_mode = config_.mode;
    output_stats->executed_mode = output_stats->requested_mode;
    output_stats->configured_units = check_group_.units().size();
    output_stats->active_units = check_group_.activeUnitCount();
  }

  const auto fill_pose_views = [this, output_pose_views]() {
      if (!output_pose_views) {
        return;
      }
      const auto & units = check_group_.units();
      output_pose_views->resize(units.size());
      for (std::size_t i = 0; i < units.size(); ++i) {
        auto & view = (*output_pose_views)[i];
        const auto & unit = units[i];
        view.runtime_index = i;
        view.active = unit.active;
        if (unit.active && unit.body) {
          view.pose = unit.body->getPose();
        } else {
          view.pose.setIdentity();
        }
      }
    };

  const auto passthrough = [&, this](MaskFallbackReason reason) {
      std::vector<MaskState> mask(input_cloud.points.size(), MaskState::Outside);
      output_cloud = input_cloud;
      if (output_mask) {
        *output_mask = mask;
      }
      if (output_keep_mask) {
        output_keep_mask->assign(input_cloud.points.size(), uint8_t{1});
      }
      if (output_stats) {
        output_stats->fallback_reason = reason;
        output_stats->input_points = input_cloud.points.size();
        output_stats->output_points = output_cloud.points.size();
        output_stats->mask_outside = input_cloud.points.size();
        output_stats->kept_points = input_cloud.points.size();
        output_stats->passthrough = true;
      }
      fill_pose_views();
      return true;
    };

  if (check_group_.empty()) {
    return passthrough(MaskFallbackReason::NoCheckUnits);
  }
  if (!check_group_.transformsComplete()) {
    return passthrough(MaskFallbackReason::IncompleteTransforms);
  }

  // Compact collision geometry classifies self returns first.
  std::vector<MaskState> mask;
  if (config_.mode == FilterMode::Containment) {
    mask_calculator_.computeMask(input_cloud, mask);
  } else {
    const IntersectionFrameOptions options = resolveIntersectionFrameOptions(frame_header);
    if (options.origin != SensorOriginType::Position) {
      return passthrough(options.origin_fallback_reason);
    }
    mask_calculator_.computeMask(input_cloud, options, mask);
  }

  const MaskRunInfo & run_info = mask_calculator_.getLastRunInfo();
  if (output_stats) {
    *output_stats = FilterExecutionStats{};
    output_stats->requested_mode = run_info.requested_mode;
    output_stats->executed_mode = run_info.executed_mode;
    output_stats->fallback_reason = run_info.fallback_reason;
    output_stats->configured_units = run_info.configured_units;
    output_stats->active_units = run_info.active_units;
  }

  if (mask.size() != input_cloud.points.size()) {
    if (output_stats) {
      output_stats->input_points = input_cloud.points.size();
      output_stats->output_points = 0;
    }
    if (output_pose_views) {
      output_pose_views->clear();
    }
    return false;
  }

  if (run_info.fallback_reason != MaskFallbackReason::None) {
    return passthrough(run_info.fallback_reason);
  }

  if (visual_model_ && config_.visual_range_tolerance > 0.0) {
    const PointCloud & beams = sensor_cloud ? *sensor_cloud : input_cloud;
    if (beams.size() != mask.size()) {
      return false;
    }
    if (!classifyVisualReturns(frame_header, filter_T_sensor, beams, mask)) {
      return passthrough(MaskFallbackReason::IncompleteTransforms);
    }
  }

  std::vector<uint8_t> keep_mask(input_cloud.points.size(), uint8_t{0});
  applyMaskPolicy(input_cloud, mask, output_cloud, output_stats, keep_mask);
  if (output_mask) {
    *output_mask = mask;
  }
  if (output_keep_mask) {
    *output_keep_mask = std::move(keep_mask);
  }
  if (output_stats) {
    output_stats->input_points = input_cloud.points.size();
    output_stats->output_points = output_cloud.points.size();
  }
  fill_pose_views();
  return true;
}

// Project a nonzero sensor-frame ray onto its cube face, then sample the pixel centre.
// The cubemap axes follow the sensor, so quantize before applying the sensor-to-filter rotation.
inline tf2::Vector3 cubemapTexelCenter(
  const tf2::Vector3 & ray, unsigned int face_pixels, int & face_axis)
{
  face_axis = 0;
  for (int axis = 1; axis < 3; ++axis) {
    if (std::abs(ray[axis]) > std::abs(ray[face_axis])) {
      face_axis = axis;
    }
  }
  tf2::Vector3 direction = ray / std::abs(ray[face_axis]);
  for (int axis = 0; axis < 3; ++axis) {
    if (axis != face_axis) {
      const double pixel = std::floor((direction[axis] + 1.0) * 0.5 * face_pixels);
      const double index = std::min(pixel, static_cast<double>(face_pixels - 1));
      direction[axis] = (index + 0.5) * (2.0 / face_pixels) - 1.0;
    }
  }
  return direction;
}

template<typename PointT>
bool MaskFilter<PointT>::matchesVisualRange(
  const tf2::Transform & filter_T_sensor, const tf2::Vector3 & sensor_ray, double range) const
{
  const unsigned int pixels = config_.visual_cubemap_face_pixels;
  const double tolerance = config_.visual_range_tolerance;
  const double min_range = config_.visual_min_range;
  const auto & origin = filter_T_sensor.getOrigin();
  const auto & rotation = filter_T_sensor.getBasis();
  int face_axis = 0;
  const tf2::Vector3 face = pixels ? cubemapTexelCenter(sensor_ray, pixels, face_axis) :
    sensor_ray / range;
  const tf2::Vector3 direction = rotation * (pixels ? face.normalized() : face);
  const double hit = visual_model_->firstHit(origin, direction, min_range, range + tolerance);
  if (std::isfinite(hit) || !pixels) {
    return std::abs(hit - range) <= tolerance;
  }

  // A rasterized silhouette can cover the texel centre while the reconstructed mesh just
  // misses it at the interpolated pose. Probe only 1/32 texel in each face axis and require
  // the same first-surface depth test. A nearer centre hit already settled occlusion above.
  const double offset = 2.0 / (32.0 * pixels);
  if (!visual_model_->mayContainSurface(origin + range * direction,
      tolerance + range * std::sqrt(2.0) * offset))
  {
    return false;
  }
  const int horizontal = (face_axis + 1) % 3;
  const int vertical = (face_axis + 2) % 3;
  for (double dx : {-offset, offset}) {
    for (double dy : {-offset, offset}) {
      tf2::Vector3 sample = face;
      sample[horizontal] += dx;
      sample[vertical] += dy;
      const double edge_hit = visual_model_->firstHit(
        origin, rotation * sample.normalized(), min_range, range + tolerance);
      if (std::abs(edge_hit - range) <= tolerance) {
        return true;
      }
    }
  }
  return false;
}

template<typename PointT>
bool MaskFilter<PointT>::classifyVisualReturns(
  const FrameHeader & frame_header, const tf2::Transform & filter_T_sensor,
  const PointCloud & sensor_cloud, std::vector<MaskState> & mask)
{
  const auto & links = visual_model_->linkNames();
  for (std::size_t i = 0; i < links.size(); ++i) {
    const tf2::Transform * collision_tf = check_group_.parentTransform(links[i]);
    if (collision_tf) {
      visual_model_->setLinkPose(i, *collision_tf);
    } else {
      tf2::Transform pose;
      if (!tf_provider_.lookupTransform(frame_header.frame_id, links[i], frame_header.time_stamp,
          pose))
      {
        return false;
      }
      visual_model_->setLinkPose(i, pose);
    }
  }

  const double tolerance = config_.visual_range_tolerance;
  const double min_range = config_.visual_min_range;
  const tf2::Vector3 & sensor_origin = filter_T_sensor.getOrigin();
  const double max_range = visual_model_->maximumRange(sensor_origin) + tolerance;
  const double max_squared = max_range * max_range;
  // Near clipping limits the predicted hit. A noisy float measurement can fall just below it.
  const double min_measured = std::max(0.0, min_range - tolerance);
  const double min_squared = min_measured * min_measured;
  for (std::size_t i = 0; i < sensor_cloud.size(); ++i) {
    if (mask[i] != MaskState::Outside) {
      continue;
    }
    const auto & point = sensor_cloud[i];
    const tf2::Vector3 ray(point.x, point.y, point.z);
    const double squared = ray.length2();
    if (!(squared > 0.0 && squared >= min_squared && squared <= max_squared)) {
      continue;
    }
    if (matchesVisualRange(filter_T_sensor, ray, std::sqrt(squared))) {
      mask[i] = MaskState::VisualSurface;
    }
  }
  return true;
}

template<typename PointT>
IntersectionFrameOptions MaskFilter<PointT>::resolveIntersectionFrameOptions(
  const FrameHeader & frame_header) const
{
  IntersectionFrameOptions options;
  options.min_sensor_dist = config_.intersection.min_sensor_dist;
  options.sensor_frame = config_.intersection.sensor_frame;

  if (config_.intersection.sensor_frame.empty()) {
    // Intersection mode needs a sensor origin; containment remains available
    // when configuration leaves the sensor frame empty.
    options.origin = SensorOriginType::None;
    options.origin_fallback_reason = MaskFallbackReason::SensorFrameEmpty;
    return options;
  }

  tf2::Transform sensor_transform;
  if (!tf_provider_.lookupTransform(
      frame_header.frame_id,
      config_.intersection.sensor_frame,
      frame_header.time_stamp,
      sensor_transform))
  {
    // A missing sensor TF only disables shadow classification for this frame.
    options.origin = SensorOriginType::None;
    options.origin_fallback_reason = MaskFallbackReason::SensorTfLookupFailed;
    return options;
  }

  options.origin = SensorOriginType::Position;
  options.sensor_pos = sensor_transform.getOrigin();
  options.origin_fallback_reason = MaskFallbackReason::None;
  return options;
}

template<typename PointT>
PointT MaskFilter<PointT>::makeBlankPoint() const
{
  PointT blank_pt{};
  if (config_.removed_point_policy == RemovedPointPolicy::Zero) {
    blank_pt.x = 0.0f;
    blank_pt.y = 0.0f;
    blank_pt.z = 0.0f;
  } else {
    blank_pt.x = std::numeric_limits<float>::quiet_NaN();
    blank_pt.y = std::numeric_limits<float>::quiet_NaN();
    blank_pt.z = std::numeric_limits<float>::quiet_NaN();
  }
  return blank_pt;
}

template<typename PointT>
bool MaskFilter<PointT>::shouldKeepState(MaskState state) const
{
  const bool outside = (state == MaskState::Outside);
  return (outside && !config_.invert) || (!outside && config_.invert);
}

template<typename PointT>
void MaskFilter<PointT>::applyMaskPolicy(
  const PointCloud & input_cloud,
  const std::vector<MaskState> & mask,
  PointCloud & output_cloud,
  FilterExecutionStats * output_stats,
  std::vector<uint8_t> & keep_mask)
{
  output_cloud.header = input_cloud.header;
  output_cloud.points.clear();
  output_cloud.points.reserve(input_cloud.points.size());

  const PointT blank_pt = makeBlankPoint();
  std::size_t inside_sample_count = 0;
  std::size_t shadow_sample_count = 0;

  for (std::size_t i = 0; i < input_cloud.points.size(); ++i) {
    const MaskState state = mask[i];
    if (output_stats) {
      if (state == MaskState::Inside) {
        ++output_stats->mask_inside;
        if (inside_sample_count < output_stats->inside_samples.size()) {
          auto & sample = output_stats->inside_samples[inside_sample_count++];
          sample.valid = true;
          sample.x = input_cloud.points[i].x;
          sample.y = input_cloud.points[i].y;
          sample.z = input_cloud.points[i].z;
        }
      } else if (state == MaskState::Shadow) {
        ++output_stats->mask_shadow;
        if (shadow_sample_count < output_stats->shadow_samples.size()) {
          auto & sample = output_stats->shadow_samples[shadow_sample_count++];
          sample.valid = true;
          sample.x = input_cloud.points[i].x;
          sample.y = input_cloud.points[i].y;
          sample.z = input_cloud.points[i].z;
        }
      } else if (state == MaskState::VisualSurface) {
        ++output_stats->mask_visual_surface;
      } else {
        ++output_stats->mask_outside;
      }
    }

    if (shouldKeepState(state)) {
      keep_mask[i] = uint8_t{1};
      output_cloud.points.push_back(input_cloud.points[i]);
      if (output_stats) {
        ++output_stats->kept_points;
      }
    } else {
      if (output_stats) {
        ++output_stats->removed_points;
      }
      if (config_.keep_organized) {
        output_cloud.points.push_back(blank_pt);
      }
    }
  }

  if (config_.keep_organized) {
    output_cloud.width = input_cloud.width;
    output_cloud.height = input_cloud.height;
    output_cloud.is_dense =
      (config_.removed_point_policy == RemovedPointPolicy::Zero) && input_cloud.is_dense;
  } else {
    output_cloud.width = static_cast<std::uint32_t>(output_cloud.points.size());
    output_cloud.height = 1;
    output_cloud.is_dense = input_cloud.is_dense;
  }
}

}  // namespace robot_self_filter_pipeline

#endif  // HSKY_LIDAR_FILTERING_CORE_ALGORITHMS_ROBOT_SELF_FILTER_MASK_FILTER_H_
