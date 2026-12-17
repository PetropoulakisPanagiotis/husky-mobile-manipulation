// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#ifndef ROBOT_SELF_FILTER_MODEL_COLLISION_BODY_H_
#define ROBOT_SELF_FILTER_MODEL_COLLISION_BODY_H_

#include <memory>
#include <string>
#include <vector>

#include <tf2/LinearMath/Transform.h>

#include "hsky_self_filtering_core/geometry/body.h"
#include "hsky_self_filtering_core/model/model_source.h"

namespace robot_self_filter_model
{

/**
 * \brief Expanded collision body attached to one parent frame.
 *
 * The builder leaves body in its identity pose. At runtime the pipeline
 * resolves parent_frame and applies filter_T_parent * pose_in_parent to body.
 */
struct CollisionBody
{
  std::string parent_frame;
  tf2::Transform pose_in_parent = tf2::Transform::getIdentity();
  std::unique_ptr<robot_self_filter_geometry::Body> body;
};

using CollisionBodies = std::vector<CollisionBody>;

/// Builds expanded collision bodies from exactly one canonical model source.
CollisionBodies buildCollisionBodies(const ModelSource & source);

/**
 * \brief Builds expanded URDF collision bodies from an explicit link map.
 *
 * This entry point bypasses link selection for focused tests and tools. It
 * throws for an empty or invalid URDF, missing links, unsupported geometry,
 * or mesh loading and body-construction failures.
 */
CollisionBodies buildCollisionBodiesFromLinkExpansions(
  const std::string & robot_description,
  const LinkExpansions & link_expansions);

/// Builds exact, unpadded bodies from bounds validated by ConfigManager/caller.
CollisionBodies buildCollisionBodiesFromFrameAttachedBoxes(const FrameAttachedBoxes & boxes);

}  // namespace robot_self_filter_model

#endif  // ROBOT_SELF_FILTER_MODEL_COLLISION_BODY_H_
