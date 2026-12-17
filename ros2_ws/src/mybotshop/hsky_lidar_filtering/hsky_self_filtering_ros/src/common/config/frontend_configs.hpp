// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#pragma once

#include <chrono>
#include <cstddef>
#include <string>

#include "common/config/point_type.hpp"


namespace robot_self_filter_ros
{

enum class FrontendKind
{
  PointCloud,
  LaserScan,
};

/// Runtime settings shared by every ROS message frontend.
struct FrontendRuntimeConfig
{
  std::string filter_frame = "base_footprint";
  std::chrono::nanoseconds tf_timeout{std::chrono::milliseconds(100)};
  double max_input_age_sec = 0.5;
  double max_future_skew_sec = 0.10;
  double output_timeout_sec = 0.5;
  bool publish_markers = false;
  std::string marker_topic = "collision_shapes";
};

struct PointCloudFrontendConfig
{
  PointType point_type = PointType::XYZ;
  std::string input_topic = "sensors/lidar/ouster/points_raw";
  std::string downsampled_output_topic = "sensors/lidar/ouster/points_downsampled";
  std::string filtered_output_topic =
    "sensors/lidar/ouster/points_self_filtered";
  bool verbose = false;
  bool downsampling_enabled = true;
  double downsampling_leaf_size = 0.05;
  std::size_t downsampling_min_points = 2;
};

struct LaserScanFrontendConfig
{
  std::string input_topic = "sensors/lidar/hokuyo/scan_raw";
  std::string output_scan_topic = "sensors/lidar/hokuyo/scan_self_filtered";
  std::string output_cloud_topic = "sensors/lidar/hokuyo/points_self_filtered";
  bool motion_compensation_enabled = false;
  std::string fixed_frame = "odom";
};

}  // namespace robot_self_filter_ros
