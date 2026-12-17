// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <stdexcept>
#include <vector>

#include <pcl/point_cloud.h>
#include <tf2/LinearMath/Transform.h>

namespace robot_self_filter_pipeline
{

struct FirstPointVoxelConfig
{
  double leaf_size = 0.05;
  std::size_t min_points = 2U;
};

/// Voxel I: select the first source record in each sufficiently populated cell.
/// The grid uses filter-frame XYZ, while the returned mask addresses the source
/// cloud in its original order. Record encoding remains the ROS adapter's job.
/// ConfigManager or the caller supplies a finite positive leaf size and a
/// positive minimum point count; this class checks only per-frame data.
class FirstPointVoxelDownsampler
{
public:
  explicit FirstPointVoxelDownsampler(const FirstPointVoxelConfig & config)
  : config_(config)
  {
  }

  template<typename PointT>
  std::vector<std::uint8_t> selectMask(
    const pcl::PointCloud<PointT> & source_cloud,
    const tf2::Transform & source_to_filter,
    const std::vector<std::uint8_t> & keep_mask) const
  {
    if (keep_mask.size() != source_cloud.size()) {
      throw std::invalid_argument("Representative voxel mask must match the source cloud size");
    }

    using Key = std::array<std::int64_t, 3>;
    struct Bucket {std::size_t count = 0U; std::size_t first = 0U;};
    std::map<Key, Bucket> voxels;
    for (std::size_t index = 0U; index < source_cloud.size(); ++index) {
      if (!keep_mask[index]) {continue;}
      const auto & point = source_cloud[index];
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
        continue;
      }
      const tf2::Vector3 p = source_to_filter * tf2::Vector3(point.x, point.y, point.z);
      Key key;
      bool representable = true;
      for (std::size_t axis = 0U; axis < 3U; ++axis) {
        // Preserve source-to-filter double arithmetic and division. Reusing a
        // float canonical cloud or a reciprocal can move boundary points.
        const double cell = std::floor(p[axis] / config_.leaf_size);
        if (!std::isfinite(cell) ||
          cell < static_cast<double>(std::numeric_limits<std::int64_t>::min()) ||
          cell >= static_cast<double>(std::numeric_limits<std::int64_t>::max()))
        {
          representable = false;
          break;
        }
        key[axis] = static_cast<std::int64_t>(cell);
      }
      if (!representable) {continue;}
      auto & bucket = voxels[key];
      if (bucket.count++ == 0U) {bucket.first = index;}
    }

    std::vector<std::uint8_t> selected(source_cloud.size(), 0U);
    for (const auto & entry : voxels) {
      if (entry.second.count >= config_.min_points) {selected[entry.second.first] = 1U;}
    }
    return selected;
  }

private:
  FirstPointVoxelConfig config_;
};

}  // namespace robot_self_filter_pipeline
