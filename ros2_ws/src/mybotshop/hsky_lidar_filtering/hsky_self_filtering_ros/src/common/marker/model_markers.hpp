// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#pragma once

#include <visualization_msgs/msg/marker_array.hpp>

#include "hsky_self_filtering_core/model/collision_body.h"
#include "hsky_self_filtering_core/model/model_source.h"

namespace robot_self_filter_ros
{

/// Converts an already-built core model into its ROS visualization.
visualization_msgs::msg::MarkerArray makeModelMarkers(
  const robot_self_filter_model::ModelSource & model_source,
  const robot_self_filter_model::CollisionBodies & collision_bodies);

}  // namespace robot_self_filter_ros
