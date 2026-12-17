// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#ifndef ROBOT_SELF_FILTER_MODEL_MODEL_SOURCE_H_
#define ROBOT_SELF_FILTER_MODEL_MODEL_SOURCE_H_

#include <array>
#include <map>
#include <string>
#include <vector>

#include <boost/variant.hpp>

#include "hsky_self_filtering_core/geometry/geometry_expansion.h"

namespace robot_self_filter_model
{

/// Complete per-link expansion keyed directly by URDF link name.
using LinkExpansions =
  std::map<std::string, robot_self_filter_geometry::GeometryExpansion>;

/// One axis-aligned box attached to a TF frame, with validated name and bounds.
struct FrameAttachedBox
{
  std::string name;
  std::string frame_id;
  std::array<double, 3> min {{0.0, 0.0, 0.0}};
  std::array<double, 3> max {{0.0, 0.0, 0.0}};
};

using FrameAttachedBoxes = std::vector<FrameAttachedBox>;


/// One complete URDF model source, including its collision-link selection policy.
struct UrdfModelSource
{
  std::string robot_description;
  bool auto_discover_collision_links = true;
  std::vector<std::string> include_links;
  std::vector<std::string> optional_include_links;
  std::vector<std::string> exclude_links;
  robot_self_filter_geometry::GeometryExpansion default_expansion;
  LinkExpansions link_expansions;
  FrameAttachedBoxes attached_boxes;  // Exact static bounds, already padded by their owner.
};

/// One complete attached-box model source.
struct FrameAttachedBoxModelSource
{
  FrameAttachedBoxes boxes;
};

/// Exactly one canonical model source selected at the configuration boundary.
/// ConfigManager or the caller validates selection options, names, expansions
/// and attached-box bounds. Model construction still checks URDF/mesh contents.
using ModelSource = boost::variant<UrdfModelSource, FrameAttachedBoxModelSource>;

inline const char * modelSourceName(const ModelSource & source)
{
  return boost::get<UrdfModelSource>(&source) ? "urdf" : "attached_box";
}

}  // namespace robot_self_filter_model

#endif  // ROBOT_SELF_FILTER_MODEL_MODEL_SOURCE_H_
