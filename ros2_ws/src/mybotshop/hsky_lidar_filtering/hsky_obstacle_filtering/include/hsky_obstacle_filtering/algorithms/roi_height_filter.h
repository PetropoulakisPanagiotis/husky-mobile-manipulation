// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace hsky_obstacle_filtering
{

struct RoiHeightConfig
{
  bool roi_enabled = true;
  std::array<double, 3> roi_min {{-3.0, -3.0, -0.5}};
  std::array<double, 3> roi_max {{5.0, 3.0, 2.5}};
  bool height_enabled = true;
  double min_height = 0.10;
  double max_height = 2.00;
};

/// Closed ROI and height selection in the caller's filter frame.
/// Non-finite XYZ are always rejected, including when both stages are disabled.
class RoiHeightFilter
{
public:
  explicit RoiHeightFilter(const RoiHeightConfig & config)
  : config_(config)
  {
    if (config_.roi_enabled) {
      for (std::size_t axis = 0U; axis < 3U; ++axis) {
        if (!std::isfinite(config_.roi_min[axis]) ||
          !std::isfinite(config_.roi_max[axis]) ||
          !(config_.roi_min[axis] < config_.roi_max[axis]))
        {
          throw std::invalid_argument("ROI bounds must be finite and increasing");
        }
      }
    }
    if (config_.height_enabled &&
      (!std::isfinite(config_.min_height) || !std::isfinite(config_.max_height) ||
      !(config_.min_height < config_.max_height)))
    {
      throw std::invalid_argument("Height bounds must be finite and increasing");
    }
  }

  template<typename PointT>
  bool accepts(const PointT & point) const
  {
    return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z) &&
           insideRoi(point) && insideHeight(point);
  }

private:
  template<typename PointT>
  bool insideRoi(const PointT & point) const
  {
    return !config_.roi_enabled ||
           (point.x >= config_.roi_min[0] && point.x <= config_.roi_max[0] &&
           point.y >= config_.roi_min[1] && point.y <= config_.roi_max[1] &&
           point.z >= config_.roi_min[2] && point.z <= config_.roi_max[2]);
  }

  template<typename PointT>
  bool insideHeight(const PointT & point) const
  {
    return !config_.height_enabled ||
           (point.z >= config_.min_height && point.z <= config_.max_height);
  }

  RoiHeightConfig config_;
};

}  // namespace hsky_obstacle_filtering
