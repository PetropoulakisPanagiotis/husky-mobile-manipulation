// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#ifndef HSKY_LIDAR_FILTERING_CORE_ALGORITHMS_ROBOT_SELF_FILTER_CHECK_GROUP_H_
#define HSKY_LIDAR_FILTERING_CORE_ALGORITHMS_ROBOT_SELF_FILTER_CHECK_GROUP_H_

#include <cstddef>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "hsky_self_filtering_core/algorithms/frame_info.h"
#include "hsky_self_filtering_core/algorithms/transform_provider.h"
#include "hsky_self_filtering_core/geometry/body.h"
#include "hsky_self_filtering_core/model/collision_body.h"

namespace robot_self_filter_pipeline
{

/// Per-frame readout of one runtime body pose for diagnostics/markers.
struct BodyPoseView
{
  BodyPoseView() {pose.setIdentity();}

  std::size_t runtime_index = 0;
  bool active = false;
  tf2::Transform pose;
};

/// One final expanded collision body plus its current-frame runtime state.
struct CheckUnit
{
  std::string parent_frame;
  tf2::Transform pose_in_parent;
  std::unique_ptr<robot_self_filter_geometry::Body> body;
  robot_self_filter_geometry::BoundingSphere bounding_sphere{
    tf2::Vector3(0.0, 0.0, 0.0), 0.0};
  bool active = false;
};

/**
 * \brief Owns all runtime collision bodies and updates their per-frame poses.
 *
 * Each update starts from an inactive state, looks up parent-frame transforms
 * into the input cloud frame, then marks only successfully updated units active. The
 * merged bounding sphere is a coarse gate for the mask calculator and is valid
 * only for the current frame.
 */
class CheckGroup
{
public:
  CheckGroup() = default;
  explicit CheckGroup(robot_self_filter_model::CollisionBodies collision_bodies);

  bool empty() const {return units_.empty();}
  std::size_t activeUnitCount() const {return active_indices_.size();}
  bool transformsComplete() const
  {
    return !units_.empty() && active_indices_.size() == units_.size();
  }

  const std::vector<CheckUnit> & units() const {return units_;}
  const std::vector<std::size_t> & activeIndices() const {return active_indices_;}

  /// Parent TF already resolved for collision geometry in the current frame.
  const tf2::Transform * parentTransform(const std::string & frame) const;

  /// Coarse bound for active expanded bodies in the current frame.
  const robot_self_filter_geometry::BoundingSphere & mergedBoundingSphere() const
  {return merged_bounding_sphere_;}

  /// Refreshes all body poses and active bounds for one input cloud frame.
  void updateFromTransforms(
    const std::string & frame_id,
    const TimeStamp & time_stamp,
    const TransformProvider & tf_provider);

private:
  static void resetBoundingSphere(robot_self_filter_geometry::BoundingSphere & sphere);
  static void updateUnitPoseAndBounds(CheckUnit & unit, const tf2::Transform & pose);
  static void resetUnit(CheckUnit & unit);
  void resetMergedBoundingSphere();
  void resetFrameState();
  void mergeActiveBoundingSpheres();

  std::map<std::string, std::pair<bool, tf2::Transform>> parent_transforms_;
  std::vector<CheckUnit> units_;
  std::vector<std::size_t> active_indices_;
  robot_self_filter_geometry::BoundingSphere merged_bounding_sphere_{
    tf2::Vector3(0.0, 0.0, 0.0), 0.0};
};

}  // namespace robot_self_filter_pipeline

#endif  // HSKY_LIDAR_FILTERING_CORE_ALGORITHMS_ROBOT_SELF_FILTER_CHECK_GROUP_H_
