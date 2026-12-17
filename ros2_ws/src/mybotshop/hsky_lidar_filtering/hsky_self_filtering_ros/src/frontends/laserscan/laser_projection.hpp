// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#pragma once

#include <tf2/buffer_core.hpp>

#include <memory>
#include <string>

#include "frontends/laserscan/laserscan_frame_adapter.hpp"

namespace robot_self_filter_ros
{

/**
 * \brief Internal projection boundary used by the LaserScan frame adapter.
 *
 * The production implementation delegates to laser_geometry::LaserProjection.
 * Keeping this narrow boundary separate lets adapter tests substitute the
 * projection operation without exposing it through the frontend interface.
 */
class LaserScanProjection
{
public:
  virtual ~LaserScanProjection() = default;

  virtual void projectLaser(
    const sensor_msgs::msg::LaserScan & scan,
    sensor_msgs::msg::PointCloud2 & cloud,
    double range_cutoff,
    int channel_options) = 0;

  virtual void transformLaserScanToPointCloud(
    const std::string & target_frame,
    const sensor_msgs::msg::LaserScan & scan,
    sensor_msgs::msg::PointCloud2 & cloud,
    tf2::BufferCore & tf_buffer,
    double range_cutoff,
    int channel_options) = 0;
};

/// Internal dependency-injection entry point; normal runtime code uses the
/// production factory declared in frame_adapter.hpp.
std::unique_ptr<LaserScanFrameAdapter> createLaserScanFrameAdapter(
  const LaserScanFrameConfig & config,
  tf2_ros::Buffer & tf_buffer,
  rcl_clock_type_t clock_type,
  robot_self_filter_model::CollisionBodies collision_bodies,
  const robot_self_filter_pipeline::FilterConfig & filter_config,
  const robot_self_filter_pipeline::TransformProvider & transform_provider,
  std::unique_ptr<LaserScanProjection> projection);

}  // namespace robot_self_filter_ros
