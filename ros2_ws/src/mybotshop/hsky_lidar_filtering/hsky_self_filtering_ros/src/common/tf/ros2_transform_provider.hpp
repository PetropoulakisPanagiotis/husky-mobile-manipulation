// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#pragma once

#include <chrono>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <tf2/exceptions.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/buffer.h>

#include "hsky_self_filtering_core/algorithms/transform_provider.h"

namespace robot_self_filter_ros
{

class Ros2TransformProvider : public robot_self_filter_pipeline::TransformProvider
{
public:
  explicit Ros2TransformProvider(
    tf2_ros::Buffer & buffer,
    rcl_clock_type_t clock_type,
    std::chrono::nanoseconds timeout = std::chrono::milliseconds(100))
  : buffer_(buffer),
    clock_type_(clock_type),
    timeout_(timeout)
  {
  }

  bool lookupTransform(
    const std::string & target_frame,
    const std::string & source_frame,
    const robot_self_filter_pipeline::TimeStamp & time_stamp,
    tf2::Transform & out) const override
  {
    const std::string target = canonicalFrame(target_frame);
    const std::string source = canonicalFrame(source_frame);
    if (target.empty() || source.empty()) {
      return false;
    }
    if (target == source) {
      out.setIdentity();
      return true;
    }

    const rclcpp::Duration timeout_duration = rclcpp::Duration::from_nanoseconds(timeout_.count());
    const rclcpp::Time transform_time(time_stamp.sec, time_stamp.nanosec, clock_type_);

    try {
      const auto transform_stamped = buffer_.lookupTransform(
        target, source, transform_time, timeout_duration);

      tf2::Quaternion q(
        transform_stamped.transform.rotation.x,
        transform_stamped.transform.rotation.y,
        transform_stamped.transform.rotation.z,
        transform_stamped.transform.rotation.w);
      tf2::Vector3 t(
        transform_stamped.transform.translation.x,
        transform_stamped.transform.translation.y,
        transform_stamped.transform.translation.z);
      out = tf2::Transform(q, t);
      return true;
    } catch (const tf2::TransformException &) {
      return false;
    }
  }

private:
  static std::string canonicalFrame(std::string frame)
  {
    while (!frame.empty() && frame.front() == '/') {
      frame.erase(frame.begin());
    }
    return frame;
  }

  tf2_ros::Buffer & buffer_;
  rcl_clock_type_t clock_type_;
  std::chrono::nanoseconds timeout_;
};

}  // namespace robot_self_filter_ros
