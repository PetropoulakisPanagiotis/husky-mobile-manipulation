// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#ifndef ROBOT_SELF_FILTER_GEOMETRY_BODY_FACTORY_H_
#define ROBOT_SELF_FILTER_GEOMETRY_BODY_FACTORY_H_

#include "hsky_self_filtering_core/geometry/body.h"
#include "hsky_self_filtering_core/geometry/geometry_expansion.h"

#include <memory>

namespace robot_self_filter_geometry
{

/// Creates the matching unexpanded Body subtype, or nullptr for an unsupported Shape.
std::unique_ptr<Body> createBodyFromShape(const Shape & shape);

/**
 * \brief Creates the matching Body subtype and applies the requested expansion.
 *
 * Spheres and meshes use generic_scale/generic_padding, boxes use their XYZ
 * values, and cylinders use their radial/axial values. Unsupported Shape types
 * return nullptr.
 */
std::unique_ptr<Body> createExpandedBodyFromShape(
  const Shape & shape,
  const GeometryExpansion & expansion);

}  // namespace robot_self_filter_geometry

#endif  // ROBOT_SELF_FILTER_GEOMETRY_BODY_FACTORY_H_
