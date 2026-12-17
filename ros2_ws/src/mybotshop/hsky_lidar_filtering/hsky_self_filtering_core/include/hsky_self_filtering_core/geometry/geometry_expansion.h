// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#ifndef ROBOT_SELF_FILTER_GEOMETRY_GEOMETRY_EXPANSION_H_
#define ROBOT_SELF_FILTER_GEOMETRY_GEOMETRY_EXPANSION_H_

#include <array>

namespace robot_self_filter_geometry
{

/**
 * \brief Scale and padding applied when a Shape becomes a runtime Body.
 *
 * Scale multiplies the source dimensions before filtering, while padding adds
 * an absolute meter margin. Generic values apply to spheres and meshes; boxes
 * use XYZ arrays and cylinders use radial/axial pairs.
 */
struct GeometryExpansion
{
  double generic_scale = 1.0;
  double generic_padding = 0.01;
  std::array<double, 3> box_scale {{1.0, 1.0, 1.0}};
  std::array<double, 3> box_padding {{0.01, 0.01, 0.01}};
  std::array<double, 2> cylinder_scale {{1.0, 1.0}};
  std::array<double, 2> cylinder_padding {{0.01, 0.01}};
};

}  // namespace robot_self_filter_geometry

#endif  // ROBOT_SELF_FILTER_GEOMETRY_GEOMETRY_EXPANSION_H_
