// SPDX-License-Identifier: BSD-3-Clause
#ifndef HSKY_SELF_FILTERING_CORE_MODEL_VISUAL_RAY_MODEL_H_
#define HSKY_SELF_FILTERING_CORE_MODEL_VISUAL_RAY_MODEL_H_

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include <tf2/LinearMath/Transform.h>

#include "hsky_self_filtering_core/model/model_source.h"

namespace robot_self_filter_model
{

/// Unpadded URDF visuals used to predict the first surface seen by a LiDAR beam.
class VisualRayModel
{
public:
  ~VisualRayModel();
  const std::vector<std::string> & linkNames() const;

  /// Set each link pose at the cloud stamp before issuing any ray queries.
  void setLinkPose(std::size_t index, const tf2::Transform & frame_T_link);
  /// Conservative upper bound over all posed visuals, measured from the sensor.
  double maximumRange(const tf2::Vector3 & origin) const;
  /// Broad phase: could a surface lie within tolerance metres of this frame-space point?
  bool mayContainSurface(const tf2::Vector3 & point, double tolerance) const;
  /// Closest surface within the inclusive range interval, or +infinity on a miss.
  double firstHit(const tf2::Vector3 & origin, const tf2::Vector3 & unit_direction,
    double min_range, double max_range) const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
  explicit VisualRayModel(const UrdfModelSource & source);
  friend std::unique_ptr<VisualRayModel> buildVisualRayModel(const UrdfModelSource &);
};

std::unique_ptr<VisualRayModel> buildVisualRayModel(const UrdfModelSource & source);

}  // namespace robot_self_filter_model
#endif  // HSKY_SELF_FILTERING_CORE_MODEL_VISUAL_RAY_MODEL_H_
