// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#pragma once

#include <memory>
#include <string>

#include <sensor_msgs/msg/point_cloud2.hpp>

#include "common/config/point_type.hpp"
#include "common/health/frame_outcome.hpp"
#include "hsky_self_filtering_core/model/collision_body.h"
#include "hsky_self_filtering_core/model/visual_ray_model.h"
#include "hsky_self_filtering_core/algorithms/filter_config.h"

#include "hsky_self_filtering_core/algorithms/filter_execution_stats.h"
#include "hsky_self_filtering_core/algorithms/transform_provider.h"

namespace robot_self_filter_ros
{

/// Immutable settings consumed by the PointCloud frame adapter.
struct PointCloudFrameConfig
{
  std::string filter_frame = "base_footprint";
  bool downsampling_enabled = true;
  double downsampling_leaf_size = 0.05;
  std::size_t downsampling_min_points = 2;
};

struct PointCloudFrameResult
{
  FrameOutcome outcome;
  sensor_msgs::msg::PointCloud2 points_filtered;
  sensor_msgs::msg::PointCloud2 points_downsampled;
  robot_self_filter_pipeline::FilterExecutionStats stats;
  std::string message;
};

/// Type-erased PointCloud2 frame adapter for one configured PCL point type.
class PointCloudFrameAdapter
{
public:
  virtual ~PointCloudFrameAdapter() = default;

  virtual PointCloudFrameResult processMessage(
    const sensor_msgs::msg::PointCloud2 & input_cloud) = 0;
};

std::unique_ptr<PointCloudFrameAdapter> createPointCloudFrameAdapter(
  PointType point_type,
  robot_self_filter_model::CollisionBodies collision_bodies,
  const robot_self_filter_pipeline::FilterConfig & filter_config,
  const PointCloudFrameConfig & frame_config,
  const robot_self_filter_pipeline::TransformProvider & transform_provider,
  std::unique_ptr<robot_self_filter_model::VisualRayModel> visual_model = nullptr);

}  // namespace robot_self_filter_ros
