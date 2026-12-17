// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#pragma once

#include <tf2_ros/buffer.h>

#include <chrono>
#include <memory>
#include <string>

#include <rclcpp/time.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "common/health/frame_outcome.hpp"
#include "hsky_self_filtering_core/model/collision_body.h"
#include "hsky_self_filtering_core/algorithms/filter_config.h"

#include "hsky_self_filtering_core/algorithms/filter_execution_stats.h"
#include "hsky_self_filtering_core/algorithms/transform_provider.h"

namespace robot_self_filter_ros
{

/// Immutable settings consumed by the LaserScan frame adapter.
struct LaserScanFrameConfig
{
  std::string filter_frame = "base_footprint";
  std::chrono::nanoseconds tf_timeout = std::chrono::milliseconds(100);
  bool motion_compensation_enabled = false;
  std::string fixed_frame = "odom";
};

struct LaserScanFrameResult
{
  FrameOutcome outcome;
  /// Valid projected beams after the robot geometry mask; cleanup-independent.
  sensor_msgs::msg::LaserScan scan;
  /// Projected self-filtered cloud; obstacle cleanup is performed after fusion.
  sensor_msgs::msg::PointCloud2 filtered_cloud;
  robot_self_filter_pipeline::FilterExecutionStats stats;
  std::string message;
};

/**
 * \brief Type-erased LaserScan frame adapter around the common typed frame pipeline.
 */
class LaserScanFrameAdapter
{
public:
  virtual ~LaserScanFrameAdapter() = default;

  virtual LaserScanFrameResult processMessage(
    const sensor_msgs::msg::LaserScan & scan) = 0;
};

std::unique_ptr<LaserScanFrameAdapter> createLaserScanFrameAdapter(
  const LaserScanFrameConfig & config,
  tf2_ros::Buffer & tf_buffer,
  rcl_clock_type_t clock_type,
  robot_self_filter_model::CollisionBodies collision_bodies,
  const robot_self_filter_pipeline::FilterConfig & filter_config,
  const robot_self_filter_pipeline::TransformProvider & transform_provider);

}  // namespace robot_self_filter_ros
