// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#include "hsky_obstacle_filtering/obstacle_filter_pipeline.h"

#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

namespace hsky_obstacle_filtering
{

ObstacleFilterPipeline::ObstacleFilterPipeline(const ObstacleFilterConfig & config)
: robot_envelope_min_(config.robot_envelope_min),
  robot_envelope_max_(config.robot_envelope_max),
  roi_height_filter_(config.roi_height),
  centroid_voxel_(config.voxel)
{
  for (std::size_t axis = 0U; axis < 3U; ++axis) {
    if (!std::isfinite(robot_envelope_min_[axis]) ||
      !std::isfinite(robot_envelope_max_[axis]) ||
      !(robot_envelope_min_[axis] < robot_envelope_max_[axis]))
    {
      throw std::invalid_argument("Shared robot envelope bounds must be finite and increasing");
    }
  }
}

ObstacleFilterPipeline::Cloud ObstacleFilterPipeline::process(const Cloud & merged_cloud) const
{
  Cloud spatial_cloud;
  spatial_cloud.header = merged_cloud.header;
  spatial_cloud.sensor_origin_ = merged_cloud.sensor_origin_;
  spatial_cloud.sensor_orientation_ = merged_cloud.sensor_orientation_;
  spatial_cloud.points.reserve(merged_cloud.points.size());

  for (const auto & point : merged_cloud.points) {
    // 1. Reject the closed shared Robot Envelope, without further Padding.
    if (point.x >= robot_envelope_min_[0] && point.x <= robot_envelope_max_[0] &&
      point.y >= robot_envelope_min_[1] && point.y <= robot_envelope_max_[1] &&
      point.z >= robot_envelope_min_[2] && point.z <= robot_envelope_max_[2])
    {
      continue;
    }
    // 2. Keep finite points inside ROI, then inside the Height interval.
    // Both predicates share one traversal rather than copying two clouds.
    if (roi_height_filter_.accepts(point)) {spatial_cloud.points.push_back(point);}
  }
  if (spatial_cloud.points.size() > std::numeric_limits<std::uint32_t>::max()) {
    throw std::length_error("Obstacle cleanup output is too large for PCL metadata");
  }
  spatial_cloud.width = static_cast<std::uint32_t>(spatial_cloud.points.size());
  spatial_cloud.height = 1U;
  spatial_cloud.is_dense = true;

  // 3. Merge remaining XYZ into Centroid Voxels (or return finite points when disabled).
  return centroid_voxel_.process(spatial_cloud);
}

}  // namespace hsky_obstacle_filtering
