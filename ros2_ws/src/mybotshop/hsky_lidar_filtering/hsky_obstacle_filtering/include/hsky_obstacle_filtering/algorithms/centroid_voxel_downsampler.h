// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <stdexcept>
#include <tuple>

#include <pcl/point_cloud.h>

namespace hsky_obstacle_filtering
{

struct CentroidVoxelConfig
{
  bool enabled = true;
  double leaf_size = 0.05;
  std::size_t min_points = 1U;
};

/// Voxel II: average accepted XYZ, retaining the first real point's other fields.
/// Non-finite points are always excluded; output cells are ordered by grid key.
template<typename PointT>
class CentroidVoxelDownsampler
{
public:
  using Cloud = pcl::PointCloud<PointT>;

  explicit CentroidVoxelDownsampler(const CentroidVoxelConfig & config)
  : config_(config)
  {
    if (config_.enabled &&
      (!std::isfinite(config_.leaf_size) || !(config_.leaf_size > 0.0) ||
      config_.min_points < 1U))
    {
      throw std::invalid_argument("Centroid voxel requires a positive leaf size and point count");
    }
  }

  Cloud process(const Cloud & input_cloud) const
  {
    Cloud output_cloud;
    output_cloud.header = input_cloud.header;
    output_cloud.sensor_origin_ = input_cloud.sensor_origin_;
    output_cloud.sensor_orientation_ = input_cloud.sensor_orientation_;

    std::map<VoxelKey, VoxelAccumulator> voxels;
    const double inverse_leaf = config_.enabled ? 1.0 / config_.leaf_size : 0.0;
    if (!config_.enabled) {output_cloud.points.reserve(input_cloud.points.size());}
    for (std::size_t index = 0U; index < input_cloud.points.size(); ++index) {
      const PointT & point = input_cloud.points[index];
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
        continue;
      }
      if (!config_.enabled) {
        output_cloud.points.push_back(point);
        continue;
      }

      const VoxelKey key {
        voxelCoordinate(point.x, inverse_leaf),
        voxelCoordinate(point.y, inverse_leaf),
        voxelCoordinate(point.z, inverse_leaf)
      };
      VoxelAccumulator & voxel = voxels[key];
      if (voxel.count == 0U) {voxel.representative_index = index;}
      voxel.sum_x += point.x;
      voxel.sum_y += point.y;
      voxel.sum_z += point.z;
      ++voxel.count;
    }

    if (config_.enabled) {
      output_cloud.points.reserve(voxels.size());
      for (const auto & entry : voxels) {
        const VoxelAccumulator & voxel = entry.second;
        if (voxel.count < config_.min_points) {continue;}
        PointT point = input_cloud.points[voxel.representative_index];
        point.x = static_cast<float>(voxel.sum_x / static_cast<double>(voxel.count));
        point.y = static_cast<float>(voxel.sum_y / static_cast<double>(voxel.count));
        point.z = static_cast<float>(voxel.sum_z / static_cast<double>(voxel.count));
        output_cloud.points.push_back(point);
      }
    }

    if (output_cloud.points.size() > std::numeric_limits<std::uint32_t>::max()) {
      throw std::length_error("Centroid voxel output is too large for PCL metadata");
    }
    output_cloud.width = static_cast<std::uint32_t>(output_cloud.points.size());
    output_cloud.height = 1U;
    output_cloud.is_dense = true;
    return output_cloud;
  }

private:
  using VoxelKey = std::tuple<std::int64_t, std::int64_t, std::int64_t>;

  struct VoxelAccumulator
  {
    std::size_t representative_index = 0U;
    double sum_x = 0.0;
    double sum_y = 0.0;
    double sum_z = 0.0;
    std::size_t count = 0U;
  };

  static std::int64_t voxelCoordinate(double coordinate, double inverse_leaf)
  {
    const double scaled = std::floor(coordinate * inverse_leaf);
    const double lowest = static_cast<double>(std::numeric_limits<std::int64_t>::lowest());
    const double highest = static_cast<double>(std::numeric_limits<std::int64_t>::max());
    if (!std::isfinite(scaled) || scaled < lowest || scaled >= highest) {
      throw std::overflow_error("Centroid voxel coordinate is out of range");
    }
    return static_cast<std::int64_t>(scaled);
  }

  CentroidVoxelConfig config_;
};

}  // namespace hsky_obstacle_filtering
