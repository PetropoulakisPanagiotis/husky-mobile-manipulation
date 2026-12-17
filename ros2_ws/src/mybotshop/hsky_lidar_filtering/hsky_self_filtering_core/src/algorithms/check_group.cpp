// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#include "hsky_self_filtering_core/algorithms/check_group.h"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace robot_self_filter_pipeline
{

CheckGroup::CheckGroup(
  robot_self_filter_model::CollisionBodies collision_bodies)
{
  resetMergedBoundingSphere();

  struct PendingCheckUnit
  {
    CheckUnit unit;
    double sort_key = 0.0;
  };

  std::vector<PendingCheckUnit> pending_units;
  pending_units.reserve(collision_bodies.size());
  for (auto & collision_body : collision_bodies) {
    if (collision_body.parent_frame.empty()) {
      throw std::runtime_error("Collision body has an empty parent frame");
    }
    if (!collision_body.body) {
      throw std::runtime_error(
              "Collision body for parent frame '" + collision_body.parent_frame +
              "' has no body");
    }

    CheckUnit unit;
    unit.parent_frame = std::move(collision_body.parent_frame);
    unit.pose_in_parent = collision_body.pose_in_parent;
    unit.body = std::move(collision_body.body);

    PendingCheckUnit pending_unit;
    pending_unit.sort_key = unit.body->computeVolume();
    pending_unit.unit = std::move(unit);
    pending_units.push_back(std::move(pending_unit));
  }

  std::stable_sort(
    pending_units.begin(),
    pending_units.end(),
    [](const PendingCheckUnit & lhs, const PendingCheckUnit & rhs) {
      return lhs.sort_key > rhs.sort_key;
    });

  // Larger bodies are tested first in the hot path, which usually finds self
  // hits earlier and reduces exact checks against small fixtures.
  units_.reserve(pending_units.size());
  for (auto & pending_unit : pending_units) {
    units_.push_back(std::move(pending_unit.unit));
  }
}

void CheckGroup::updateFromTransforms(
  const std::string & frame_id,
  const TimeStamp & time_stamp,
  const TransformProvider & tf_provider)
{
  // Start each cloud from an inactive state so failed TF lookups cannot reuse a
  // previous frame's pose or bounding sphere.
  resetFrameState();
  if (units_.empty()) {
    return;
  }

  // Several collision entries (and every static AABB in the same frame) share
  // one transform. Cache both successful and failed lookups for this frame.
  for (std::size_t i = 0; i < units_.size(); ++i) {
    auto & unit = units_[i];
    if (unit.parent_frame.empty() || !unit.body) {
      continue;
    }

    auto cached = parent_transforms_.find(unit.parent_frame);
    if (cached == parent_transforms_.end()) {
      tf2::Transform transform = tf2::Transform::getIdentity();
      const bool found = tf_provider.lookupTransform(
        frame_id, unit.parent_frame, time_stamp, transform);
      cached = parent_transforms_.emplace(
        unit.parent_frame, std::make_pair(found, transform)).first;
    }
    if (!cached->second.first) {
      continue;
    }
    const tf2::Transform & tf2_transform = cached->second.second;

    // The shape pose is stored parent-relative; compose it after the dynamic
    // parent transform to get the body pose in the input cloud frame.
    const tf2::Transform body_pose = tf2_transform * unit.pose_in_parent;
    updateUnitPoseAndBounds(unit, body_pose);
    unit.active = true;
    active_indices_.push_back(i);
  }

  if (active_indices_.empty()) {
    return;
  }

  // The merged sphere is a coarse frame-level gate used before per-body checks.
  mergeActiveBoundingSpheres();
}

const tf2::Transform * CheckGroup::parentTransform(const std::string & frame) const
{
  const auto found = parent_transforms_.find(frame);
  return found != parent_transforms_.end() && found->second.first ? &found->second.second : nullptr;
}

void CheckGroup::resetBoundingSphere(
  robot_self_filter_geometry::BoundingSphere & sphere)
{
  sphere.center.setValue(0.0, 0.0, 0.0);
  sphere.radius = 0.0;
}

void CheckGroup::updateUnitPoseAndBounds(
  CheckUnit & unit,
  const tf2::Transform & pose)
{
  unit.body->setPose(pose);
  unit.body->computeBoundingSphere(unit.bounding_sphere);
}

void CheckGroup::resetUnit(CheckUnit & unit)
{
  unit.active = false;
  const tf2::Transform identity = tf2::Transform::getIdentity();
  if (unit.body) {
    unit.body->setPose(identity);
  }
  resetBoundingSphere(unit.bounding_sphere);
}

void CheckGroup::resetMergedBoundingSphere()
{
  resetBoundingSphere(merged_bounding_sphere_);
}

void CheckGroup::resetFrameState()
{
  parent_transforms_.clear();
  active_indices_.clear();
  resetMergedBoundingSphere();
  for (auto & unit : units_) {
    resetUnit(unit);
  }
}

void CheckGroup::mergeActiveBoundingSpheres()
{
  std::vector<robot_self_filter_geometry::BoundingSphere> active_spheres;
  active_spheres.reserve(active_indices_.size());

  for (const std::size_t index : active_indices_) {
    if (index >= units_.size()) {
      continue;
    }

    active_spheres.push_back(units_[index].bounding_sphere);
  }

  robot_self_filter_geometry::mergeBoundingSpheres(
    active_spheres, merged_bounding_sphere_);
}

}  // namespace robot_self_filter_pipeline
