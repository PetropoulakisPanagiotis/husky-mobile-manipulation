// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#ifndef HSKY_LIDAR_FILTERING_CORE_ALGORITHMS_ROBOT_SELF_FILTER_TRANSFORM_PROVIDER_H_
#define HSKY_LIDAR_FILTERING_CORE_ALGORITHMS_ROBOT_SELF_FILTER_TRANSFORM_PROVIDER_H_

#include <string>

#include <tf2/LinearMath/Transform.h>

#include "hsky_self_filtering_core/algorithms/frame_info.h"

namespace robot_self_filter_pipeline
{

/**
 * \brief Minimal transform lookup interface used by the pipeline layer.
 *
 * Implementations must return the transform from source_frame into target_frame
 * at time_stamp and leave out usable only when true is returned. The pipeline
 * treats false as a per-link or per-sensor lookup miss and never throws through
 * this interface.
 */
class TransformProvider
{
public:
  virtual ~TransformProvider() = default;

  virtual bool lookupTransform(
    const std::string & target_frame,
    const std::string & source_frame,
    const TimeStamp & time_stamp,
    tf2::Transform & out) const = 0;
};

}  // namespace robot_self_filter_pipeline

#endif  // HSKY_LIDAR_FILTERING_CORE_ALGORITHMS_ROBOT_SELF_FILTER_TRANSFORM_PROVIDER_H_
