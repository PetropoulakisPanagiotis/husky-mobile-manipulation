// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#ifndef HSKY_LIDAR_FILTERING_CORE_ALGORITHMS_ROBOT_SELF_FILTER_FILTER_EXECUTION_STATS_H_
#define HSKY_LIDAR_FILTERING_CORE_ALGORITHMS_ROBOT_SELF_FILTER_FILTER_EXECUTION_STATS_H_

#include <array>
#include <cstddef>

#include "hsky_self_filtering_core/algorithms/mask_config.h"

namespace robot_self_filter_pipeline
{

struct FilterExecutionStats
{
  std::size_t input_points = 0;
  std::size_t output_points = 0;
  std::size_t kept_points = 0;
  std::size_t removed_points = 0;
  std::size_t mask_inside = 0;
  std::size_t mask_outside = 0;
  std::size_t mask_shadow = 0;
  std::size_t mask_visual_surface = 0;
  bool passthrough = false;

  FilterMode requested_mode = FilterMode::Containment;
  FilterMode executed_mode = FilterMode::Containment;
  MaskFallbackReason fallback_reason = MaskFallbackReason::None;

  std::size_t configured_units = 0;
  std::size_t active_units = 0;

  struct PointSample
  {
    bool valid = false;
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
  };

  std::array<PointSample, 3> inside_samples{};
  std::array<PointSample, 3> shadow_samples{};
};

}  // namespace robot_self_filter_pipeline

#endif  // HSKY_LIDAR_FILTERING_CORE_ALGORITHMS_ROBOT_SELF_FILTER_FILTER_EXECUTION_STATS_H_
