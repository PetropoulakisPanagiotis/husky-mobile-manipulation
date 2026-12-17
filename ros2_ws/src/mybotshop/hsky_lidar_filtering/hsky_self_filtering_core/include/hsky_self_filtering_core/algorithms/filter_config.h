// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#ifndef HSKY_LIDAR_FILTERING_CORE_ALGORITHMS_ROBOT_SELF_FILTER_FILTER_CONFIG_H_
#define HSKY_LIDAR_FILTERING_CORE_ALGORITHMS_ROBOT_SELF_FILTER_FILTER_CONFIG_H_

#include <string>

namespace robot_self_filter_pipeline
{

/// Mask classification mode used by configuration and runtime reporting.
enum class FilterMode
{
  /// Remove points contained by scaled/padded self geometry.
  Containment,
  /// Also remove points shadowed by self geometry along the sensor ray.
  Intersection,
};

constexpr const char * filterModeName(const FilterMode mode) noexcept
{
  switch (mode) {
    case FilterMode::Containment:
      return "containment";
    case FilterMode::Intersection:
      return "intersection";
  }
  return "unknown";
}

/// Replacement value used only when removed points must keep organized slots.
enum class RemovedPointPolicy
{
  NaN,
  Zero,
};

constexpr const char * removedPointPolicyName(const RemovedPointPolicy policy) noexcept
{
  switch (policy) {
    case RemovedPointPolicy::NaN:
      return "nan";
    case RemovedPointPolicy::Zero:
      return "zero";
  }
  return "unknown";
}

/**
 * \brief Sensor-frame settings for shadow classification.
 *
 * sensor_frame is resolved into the input cloud frame before the mask
 * calculator runs. The ROS config manager uses an empty sensor_frame to select
 * containment mode. min_sensor_dist protects the ray direction from points too
 * close to the sensor origin.
 */
struct IntersectionConfig
{
  std::string sensor_frame;
  double min_sensor_dist = 0.01;
};

/**
 * \brief Pure pipeline configuration independent of ROS parameters and topics.
 *
 * mode selects how MaskState values are computed. keep_organized controls
 * output layout: false compacts kept points, true keeps input slots and writes
 * RemovedPointPolicy values into removed slots. invert flips the final
 * keep/remove decision; it does not change the MaskState assigned to a point.
 */
struct FilterConfig
{
  FilterMode mode = FilterMode::Containment;
  bool keep_organized = false;
  RemovedPointPolicy removed_point_policy = RemovedPointPolicy::NaN;
  bool invert = false;
  IntersectionConfig intersection;
  // With a visual model, match LiDAR ranges to the nearest rendered robot surface.
  // Zero tolerance disables this check. Both distances are in metres.
  double visual_range_tolerance = 0.0;
  double visual_min_range = 0.0;
  // Gazebo GPU LiDAR samples a cubemap texel; zero selects the unquantized ray.
  unsigned int visual_cubemap_face_pixels = 0;
};

}  // namespace robot_self_filter_pipeline

#endif  // HSKY_LIDAR_FILTERING_CORE_ALGORITHMS_ROBOT_SELF_FILTER_FILTER_CONFIG_H_
