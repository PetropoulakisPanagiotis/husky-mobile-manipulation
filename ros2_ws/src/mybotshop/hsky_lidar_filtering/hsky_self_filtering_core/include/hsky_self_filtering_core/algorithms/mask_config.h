// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#ifndef HSKY_LIDAR_FILTERING_CORE_ALGORITHMS_ROBOT_SELF_FILTER_MASK_CONFIG_H_
#define HSKY_LIDAR_FILTERING_CORE_ALGORITHMS_ROBOT_SELF_FILTER_MASK_CONFIG_H_

#include <cstddef>
#include <cstdint>
#include <string>

#include <tf2/LinearMath/Vector3.h>

#include "hsky_self_filtering_core/algorithms/filter_config.h"

namespace robot_self_filter_pipeline
{

/**
 * \brief Per-point semantic classification produced by the mask calculator.
 *
 * The pipeline maps these states to keep/remove later. Inverting the filter
 * output never rewrites the state itself.
 */
enum class MaskState : uint8_t
{
  /// Point lies inside scaled/padded self geometry.
  Inside = 0,
  /// Point is not self geometry and is not hidden behind self geometry.
  Outside = 1,
  /// Point is outside the body but the ray toward the sensor crosses self geometry.
  Shadow = 2,
  /// Measured range matches the first rendered robot surface on this ray.
  VisualSurface = 3,
};

/// How the intersection mask receives the sensor origin in the input cloud frame.
enum class SensorOriginType
{
  /// Unresolved frame name; callers must resolve this before classification.
  Frame,
  /// sensor_pos already contains the resolved origin in the cloud frame.
  Position,
  /// No usable sensor origin is available; intersection must fall back.
  None,
};

/**
 * \brief Records why a requested run could not execute as configured.
 *
 * NoCheckUnits means no geometry was configured. NoActiveUnits means geometry
 * exists but every per-link TF failed for the frame, so the pipeline treats the
 * cloud as passthrough. Sensor-origin failures affect only intersection shadow
 * classification; containment still runs.
 */
enum class MaskFallbackReason : uint8_t
{
  None = 0,
  NoCheckUnits = 1,
  NoActiveUnits = 2,
  SensorOriginNone = 3,
  SensorFrameEmpty = 4,
  SensorTfLookupFailed = 5,
  /// At least one required body transform failed; no partial filtering is used.
  IncompleteTransforms = 6,
  /// The self mask succeeded, but the cleanup/output frame transform failed.
  OutputFrameTfLookupFailed = 7,
};

constexpr const char * maskFallbackReasonName(const MaskFallbackReason reason) noexcept
{
  switch (reason) {
    case MaskFallbackReason::None:
      return "none";
    case MaskFallbackReason::NoCheckUnits:
      return "no_check_units";
    case MaskFallbackReason::NoActiveUnits:
      return "no_active_units";
    case MaskFallbackReason::SensorOriginNone:
      return "sensor_origin_none";
    case MaskFallbackReason::SensorFrameEmpty:
      return "sensor_frame_empty";
    case MaskFallbackReason::SensorTfLookupFailed:
      return "sensor_tf_lookup_failed";
    case MaskFallbackReason::IncompleteTransforms:
      return "incomplete_transforms";
    case MaskFallbackReason::OutputFrameTfLookupFailed:
      return "output_frame_tf_lookup_failed";
  }
  return "unknown";
}

/**
 * \brief Resolved sensor-origin options passed into intersection classification.
 *
 * FilterMaskCalculator accepts only Position or None. Frame is a pre-resolution
 * state used to keep the type explicit at configuration boundaries.
 */
struct IntersectionFrameOptions
{
  SensorOriginType origin = SensorOriginType::Frame;
  std::string sensor_frame;
  tf2::Vector3 sensor_pos{0.0, 0.0, 0.0};
  double min_sensor_dist = 0.01;
  MaskFallbackReason origin_fallback_reason = MaskFallbackReason::SensorOriginNone;
};

/// Lightweight diagnostics for the most recent mask calculation.
struct MaskRunInfo
{
  FilterMode requested_mode = FilterMode::Containment;
  FilterMode executed_mode = FilterMode::Containment;
  MaskFallbackReason fallback_reason = MaskFallbackReason::None;
  std::size_t configured_units = 0;
  std::size_t active_units = 0;
};

}  // namespace robot_self_filter_pipeline

#endif  // HSKY_LIDAR_FILTERING_CORE_ALGORITHMS_ROBOT_SELF_FILTER_MASK_CONFIG_H_
