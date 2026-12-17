// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#pragma once

#include <string>

#include <rclcpp/time.hpp>
#include <std_msgs/msg/header.hpp>

namespace robot_self_filter_ros
{

enum class TimestampStatus
{
  Usable,
  EmptyFrameId,
  InvalidTimestamp,
  TooFarInFuture,
  Stale,
};

struct TimestampCheck
{
  TimestampStatus status = TimestampStatus::InvalidTimestamp;
  double age_sec = 0.0;
  std::string message;

  bool usable() const {return status == TimestampStatus::Usable;}
};

class TimestampGuard
{
public:
  TimestampGuard(
    double max_input_age_sec,
    double max_future_skew_sec,
    std::string input_description = "input");

  TimestampCheck check(
    const std_msgs::msg::Header & header,
    const rclcpp::Time & now) const;

private:
  double max_input_age_sec_;
  double max_future_skew_sec_;
  std::string input_description_;
};

}  // namespace robot_self_filter_ros
