// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#ifndef HSKY_LIDAR_FILTERING_CORE_ALGORITHMS_ROBOT_SELF_FILTER_FILTER_MASK_CALCULATOR_H_
#define HSKY_LIDAR_FILTERING_CORE_ALGORITHMS_ROBOT_SELF_FILTER_FILTER_MASK_CALCULATOR_H_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <vector>

#include <pcl/point_cloud.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>

#include "hsky_self_filtering_core/algorithms/mask_config.h"
#include "hsky_self_filtering_core/algorithms/check_group.h"
#include "hsky_self_filtering_core/geometry/body.h"

namespace robot_self_filter_pipeline
{

/**
 * \brief Computes per-point self-filter mask states for one CheckGroup frame.
 *
 * The calculator reads active bodies and merged bounds from CheckGroup; callers
 * must refresh CheckGroup before calling. Inside means the point is contained
 * by scaled/padded self geometry, Outside means it is clear, and Shadow means
 * it is outside the body but occluded by self geometry along the sensor ray.
 * If no body is active for the frame, all points are reported Outside so the
 * pipeline can pass through. If only the sensor origin is missing, containment
 * still runs and only shadow classification is skipped.
 */
template<typename PointT>
class FilterMaskCalculator
{
public:
  using PointCloud = pcl::PointCloud<PointT>;

  explicit FilterMaskCalculator(const CheckGroup & check_group);

  /// Runs containment-only classification.
  void computeMask(
    const PointCloud & input_cloud,
    std::vector<MaskState> & output_mask);

  /// Runs intersection classification after the caller resolves the sensor origin.
  void computeMask(
    const PointCloud & input_cloud,
    const IntersectionFrameOptions & options,
    std::vector<MaskState> & output_mask);

  const MaskRunInfo & getLastRunInfo() const {return last_run_info_;}

private:
  /// Cached raw pointers into CheckGroup units for the duration of one mask run.
  struct ActiveUnit
  {
    std::size_t index = 0;
    const CheckUnit * unit = nullptr;
    const robot_self_filter_geometry::Body * body = nullptr;
    const robot_self_filter_geometry::OrientedBoxBody * box = nullptr;
  };

  void refreshActiveUnits();
  void computeContainmentMask(const PointCloud & input_cloud, std::vector<MaskState> & output_mask);
  void computeIntersectionMask(
    const PointCloud & input_cloud,
    std::vector<MaskState> & output_mask);

  void resetRunInfo(FilterMode requested_mode);

  bool isInsideMergedSphere(
    const tf2::Vector3 & pt,
    const robot_self_filter_geometry::BoundingSphere & bound) const;
  bool isInsideAnyBody(const tf2::Vector3 & pt) const;

  bool isIntersectMergedSphere(
    const tf2::Vector3 & segment_origin,
    const tf2::Vector3 & segment_dir,
    double segment_length,
    const robot_self_filter_geometry::BoundingSphere & sphere) const;
  bool isIntersectBoundingSphere(
    const tf2::Vector3 & pt,
    const tf2::Vector3 & ray_dir,
    const robot_self_filter_geometry::BoundingSphere & sphere) const;
  bool isIntersected(
    const tf2::Vector3 & pt, const tf2::Vector3 & ray_dir,
    double max_ray_length) const;

  void fallbackToAllOutside(std::vector<MaskState> & mask, MaskFallbackReason reason);
  void fallbackToContainment(
    const PointCloud & input_cloud,
    std::vector<MaskState> & output_mask,
    MaskFallbackReason reason);

  const CheckGroup & check_group_;

  tf2::Vector3 sensor_pos_{0, 0, 0};
  double min_sensor_dist_{0.01};

  std::vector<ActiveUnit> active_units_;
  MaskRunInfo last_run_info_;
};

template<typename PointT>
FilterMaskCalculator<PointT>::FilterMaskCalculator(const CheckGroup & check_group)
: check_group_(check_group)
{
  active_units_.reserve(check_group_.units().size());
  resetRunInfo(FilterMode::Containment);
}

template<typename PointT>
void FilterMaskCalculator<PointT>::computeMask(
  const PointCloud & input_cloud,
  std::vector<MaskState> & output_mask)
{
  resetRunInfo(FilterMode::Containment);
  output_mask.resize(input_cloud.points.size());

  if (check_group_.empty()) {
    // With no configured geometry, no point can be marked as self geometry.
    fallbackToAllOutside(output_mask, MaskFallbackReason::NoCheckUnits);
    return;
  }

  refreshActiveUnits();
  last_run_info_.active_units = active_units_.size();
  if (active_units_.empty()) {
    // Missing TF for every unit means the caller should get a passthrough cloud.
    fallbackToAllOutside(output_mask, MaskFallbackReason::NoActiveUnits);
    return;
  }

  computeContainmentMask(input_cloud, output_mask);
}

template<typename PointT>
void FilterMaskCalculator<PointT>::computeMask(
  const PointCloud & input_cloud,
  const IntersectionFrameOptions & options,
  std::vector<MaskState> & output_mask)
{
  resetRunInfo(FilterMode::Intersection);
  output_mask.resize(input_cloud.points.size());

  if (check_group_.empty()) {
    // No geometry can participate in ray intersection or shadow classification.
    fallbackToAllOutside(output_mask, MaskFallbackReason::NoCheckUnits);
    return;
  }

  refreshActiveUnits();
  last_run_info_.active_units = active_units_.size();
  if (active_units_.empty()) {
    // All TF lookups failed; report the fallback and let the pipeline pass through.
    fallbackToAllOutside(output_mask, MaskFallbackReason::NoActiveUnits);
    return;
  }

  switch (options.origin) {
    case SensorOriginType::None:
      {
        // Intersection cannot classify shadows without a sensor origin; containment
        // is still valid and avoids dropping clear points solely because TF is absent.
        const MaskFallbackReason reason =
          options.origin_fallback_reason == MaskFallbackReason::None ?
          MaskFallbackReason::SensorOriginNone :
          options.origin_fallback_reason;
        fallbackToContainment(input_cloud, output_mask, reason);
        return;
      }
    case SensorOriginType::Position:
      sensor_pos_ = options.sensor_pos;
      break;
    case SensorOriginType::Frame:
      throw std::invalid_argument(
              "SensorOriginType::Frame is not supported in FilterMaskCalculator::computeMask(); "
              "resolve sensor origin before calling.");
    default:
      throw std::invalid_argument(
              "Unhandled SensorOriginType in FilterMaskCalculator::computeMask()");
  }

  min_sensor_dist_ = options.min_sensor_dist;
  last_run_info_.executed_mode = FilterMode::Intersection;
  computeIntersectionMask(input_cloud, output_mask);
}

template<typename PointT>
void FilterMaskCalculator<PointT>::refreshActiveUnits()
{
  active_units_.clear();

  // Cache only active, fully constructed units; the hot loops avoid ownership or
  // type checks except for the box fast path.
  const auto & units = check_group_.units();
  for (const std::size_t index : check_group_.activeIndices()) {
    if (index >= units.size()) {
      continue;
    }

    const auto & unit = units[index];
    if (!unit.active || !unit.body) {
      continue;
    }

    ActiveUnit active_unit;
    active_unit.index = index;
    active_unit.unit = &unit;
    active_unit.body = unit.body.get();
    if (active_unit.body->getType() == robot_self_filter_geometry::BOX) {
      active_unit.box =
        dynamic_cast<const robot_self_filter_geometry::OrientedBoxBody *>(active_unit.body);
    }
    active_units_.push_back(active_unit);
  }
}

template<typename PointT>
void FilterMaskCalculator<PointT>::computeContainmentMask(
  const PointCloud & input_cloud,
  std::vector<MaskState> & output_mask)
{
  const std::int64_t point_count = static_cast<std::int64_t>(input_cloud.points.size());
#if defined(ROBOT_SELF_FILTER_USE_OPENMP)
#pragma omp parallel for if(point_count > 10000) schedule(static)
#endif
  for (std::int64_t i = 0; i < point_count; ++i) {
    const tf2::Vector3 pt(input_cloud.points[i].x, input_cloud.points[i].y,
      input_cloud.points[i].z);
    // Merged sphere rejects most points before exact per-body containment checks.
    output_mask[i] = (
      isInsideMergedSphere(pt, check_group_.mergedBoundingSphere()) &&
      isInsideAnyBody(pt)) ? MaskState::Inside : MaskState::Outside;
  }
}

template<typename PointT>
void FilterMaskCalculator<PointT>::computeIntersectionMask(
  const PointCloud & input_cloud,
  std::vector<MaskState> & output_mask)
{
  const double min_sensor_dist_sq = min_sensor_dist_ * min_sensor_dist_;
  const std::int64_t point_count = static_cast<std::int64_t>(input_cloud.points.size());

#if defined(ROBOT_SELF_FILTER_USE_OPENMP)
#pragma omp parallel for if(point_count > 10000) schedule(static)
#endif
  for (std::int64_t i = 0; i < point_count; ++i) {
    const tf2::Vector3 pt(input_cloud.points[i].x, input_cloud.points[i].y,
      input_cloud.points[i].z);
    // Contained points are self returns regardless of the sensor ray.
    if (isInsideMergedSphere(pt, check_group_.mergedBoundingSphere()) && isInsideAnyBody(pt)) {
      output_mask[i] = MaskState::Inside;
      continue;
    }

    const tf2::Vector3 to_sensor = sensor_pos_ - pt;
    const double to_sensor_sq = to_sensor.length2();
    if (to_sensor_sq < min_sensor_dist_sq) {
      // Very near-sensor points produce unstable ray directions; treat them as
      // self to avoid leaking artifacts from the sensor origin.
      output_mask[i] = MaskState::Inside;
      continue;
    }

    const double to_sensor_dist = std::sqrt(to_sensor_sq);
    const tf2::Vector3 ray_dir = to_sensor / to_sensor_dist;
    // Shadow means the point is outside the body but the segment back to the
    // sensor intersects scaled self geometry.
    output_mask[i] =
      isIntersected(pt, ray_dir, to_sensor_dist) ? MaskState::Shadow : MaskState::Outside;
  }
}

template<typename PointT>
void FilterMaskCalculator<PointT>::resetRunInfo(FilterMode requested_mode)
{
  last_run_info_ = MaskRunInfo{};
  last_run_info_.requested_mode = requested_mode;
  last_run_info_.executed_mode = requested_mode;
  last_run_info_.fallback_reason = MaskFallbackReason::None;
  last_run_info_.configured_units = check_group_.units().size();
  last_run_info_.active_units = 0;
}

template<typename PointT>
bool FilterMaskCalculator<PointT>::isInsideMergedSphere(
  const tf2::Vector3 & pt,
  const robot_self_filter_geometry::BoundingSphere & bound) const
{
  if (bound.radius <= 0.0) {
    return false;
  }

  const double radius_sq = bound.radius * bound.radius;
  return (pt - bound.center).length2() < radius_sq;
}

template<typename PointT>
bool FilterMaskCalculator<PointT>::isInsideAnyBody(
  const tf2::Vector3 & pt) const
{
  for (const ActiveUnit & active_unit : active_units_) {
    if (!active_unit.unit) {
      continue;
    }

    const auto & bound = active_unit.unit->bounding_sphere;
    if (bound.radius <= 0.0) {
      continue;
    }

    const double radius_sq = bound.radius * bound.radius;
    if ((pt - bound.center).length2() >= radius_sq) {
      continue;
    }

    if (active_unit.box) {
      if (active_unit.box->containsPointFast(pt)) {
        return true;
      }
      continue;
    }

    if (active_unit.body && active_unit.body->containsPoint(pt)) {
      return true;
    }
  }
  return false;
}

template<typename PointT>
bool FilterMaskCalculator<PointT>::isIntersected(
  const tf2::Vector3 & pt,
  const tf2::Vector3 & ray_dir,
  double max_ray_length) const
{
  if (!isIntersectMergedSphere(
      pt, ray_dir, max_ray_length, check_group_.mergedBoundingSphere()))
  {
    // The merged sphere is a coarse segment gate before per-body ray tests.
    return false;
  }

  for (const ActiveUnit & active_unit : active_units_) {
    if (!active_unit.unit) {
      continue;
    }

    if (!isIntersectBoundingSphere(pt, ray_dir, active_unit.unit->bounding_sphere)) {
      continue;
    }

    if (active_unit.box) {
      if (active_unit.box->intersectsRaySegmentFast(pt, ray_dir, max_ray_length, nullptr)) {
        return true;
      }
      continue;
    }

    if (active_unit.body &&
      active_unit.body->intersectsRaySegment(pt, ray_dir, max_ray_length, nullptr))
    {
      return true;
    }
  }
  return false;
}

template<typename PointT>
bool FilterMaskCalculator<PointT>::isIntersectBoundingSphere(
  const tf2::Vector3 & pt,
  const tf2::Vector3 & ray_dir,
  const robot_self_filter_geometry::BoundingSphere & sphere) const
{
  const double radius_sq = sphere.radius * sphere.radius;
  if (radius_sq <= 0.0) {
    return false;
  }

  const tf2::Vector3 to_center = sphere.center - pt;
  const double projection = ray_dir.dot(to_center);
  if (projection < 0.0) {
    return false;
  }

  const double closest_distance_sq = to_center.length2() - (projection * projection);
  return closest_distance_sq < radius_sq;
}

template<typename PointT>
bool FilterMaskCalculator<PointT>::isIntersectMergedSphere(
  const tf2::Vector3 & segment_origin,
  const tf2::Vector3 & segment_dir,
  double segment_length,
  const robot_self_filter_geometry::BoundingSphere & sphere) const
{
  const double radius_sq = sphere.radius * sphere.radius;
  if (radius_sq <= 0.0 || segment_length <= 0.0) {
    return false;
  }

  const tf2::Vector3 to_center = sphere.center - segment_origin;
  const double projection = segment_dir.dot(to_center);
  const double clamped_projection = std::max(0.0, std::min(segment_length, projection));
  const tf2::Vector3 closest_point = segment_origin + segment_dir * clamped_projection;
  return (closest_point - sphere.center).length2() < radius_sq;
}

template<typename PointT>
void FilterMaskCalculator<PointT>::fallbackToAllOutside(
  std::vector<MaskState> & mask,
  MaskFallbackReason reason)
{
  std::fill(mask.begin(), mask.end(), MaskState::Outside);
  last_run_info_.executed_mode = FilterMode::Containment;
  last_run_info_.fallback_reason = reason;
}

template<typename PointT>
void FilterMaskCalculator<PointT>::fallbackToContainment(
  const PointCloud & input_cloud,
  std::vector<MaskState> & output_mask,
  MaskFallbackReason reason)
{
  last_run_info_.executed_mode = FilterMode::Containment;
  last_run_info_.fallback_reason = reason;
  computeContainmentMask(input_cloud, output_mask);
}

}  // namespace robot_self_filter_pipeline

#endif  // HSKY_LIDAR_FILTERING_CORE_ALGORITHMS_ROBOT_SELF_FILTER_FILTER_MASK_CALCULATOR_H_
