// Copyright 2026 petropoulakis
//
// Use of this source code is governed by a BSD-style
// license that can be found in the LICENSE file or at
// https://developers.google.com/open-source/licenses/bsd

#pragma once

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2/LinearMath/Transform.h>

#include <cmath>
#include <cstdint>
#include <string>

#include <rclcpp/time.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "hsky_lidar_fusion/pointcloud2_xyz.hpp"

namespace hsky_lidar_fusion
{

using FusionPoint = pcl::PointXYZ;
using FusionCloud = pcl::PointCloud<FusionPoint>;

inline FusionCloud::Ptr transformFiniteCloud(
  const sensor_msgs::msg::PointCloud2 & message,
  const tf2::Transform & input_to_target)
{
  FusionCloud::Ptr input(new FusionCloud);
  readPointCloud2Xyz(message, *input);

  FusionCloud::Ptr output(new FusionCloud);
  output->points.reserve(input->points.size());
  for (const auto & point : input->points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;
    }
    const tf2::Vector3 transformed =
      input_to_target * tf2::Vector3(point.x, point.y, point.z);
    if (std::isfinite(transformed.x()) && std::isfinite(transformed.y()) &&
      std::isfinite(transformed.z()))
    {
      output->points.emplace_back(
        static_cast<float>(transformed.x()),
        static_cast<float>(transformed.y()),
        static_cast<float>(transformed.z()));
    }
  }
  output->width = static_cast<std::uint32_t>(output->points.size());
  output->height = 1U;
  output->is_dense = true;
  return output;
}

inline sensor_msgs::msg::PointCloud2 concatenateClouds(
  const FusionCloud & ouster,
  const FusionCloud & hokuyo,
  const rclcpp::Time & output_time,
  const std::string & target_frame)
{
  FusionCloud fused;
  fused.points.reserve(ouster.points.size() + hokuyo.points.size());
  fused.points.insert(fused.points.end(), ouster.points.begin(), ouster.points.end());
  fused.points.insert(fused.points.end(), hokuyo.points.begin(), hokuyo.points.end());
  fused.width = static_cast<std::uint32_t>(fused.points.size());
  fused.height = 1U;
  fused.is_dense = true;

  sensor_msgs::msg::PointCloud2 output;
  pcl::toROSMsg(fused, output);
  output.header.stamp = output_time;
  output.header.frame_id = target_frame;
  return output;
}

}  // namespace hsky_lidar_fusion
