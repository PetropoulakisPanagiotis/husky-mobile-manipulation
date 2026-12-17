// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#include "common/health/timestamp_guard.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

namespace robot_self_filter_ros
{

TimestampGuard::TimestampGuard(
  double max_input_age_sec,
  double max_future_skew_sec,
  std::string input_description)
: max_input_age_sec_(max_input_age_sec),
  max_future_skew_sec_(max_future_skew_sec),
  input_description_(std::move(input_description))
{
  if (input_description_.empty()) {
    throw std::invalid_argument("Timestamp input description must not be empty");
  }
}

TimestampCheck TimestampGuard::check(
  const std_msgs::msg::Header & header,
  const rclcpp::Time & now) const
{
  TimestampCheck result;
  if (header.frame_id.empty()) {
    result.status = TimestampStatus::EmptyFrameId;
    result.message = input_description_ + " has empty frame_id";
    return result;
  }

  try {
    const rclcpp::Time stamp(header.stamp, now.get_clock_type());
    result.age_sec = (now - stamp).seconds();
  } catch (const std::exception &) {
    result.status = TimestampStatus::InvalidTimestamp;
    result.message = input_description_ + " timestamp is invalid";
    return result;
  }

  if (!std::isfinite(result.age_sec)) {
    result.status = TimestampStatus::InvalidTimestamp;
    result.message = input_description_ + " timestamp is invalid";
    return result;
  }
  if (result.age_sec < -max_future_skew_sec_) {
    result.status = TimestampStatus::TooFarInFuture;
    result.message = input_description_ + " timestamp is too far in the future";
    return result;
  }
  if (max_input_age_sec_ > 0.0 && result.age_sec > max_input_age_sec_) {
    result.status = TimestampStatus::Stale;
    result.message = input_description_ + " is stale";
    return result;
  }

  result.status = TimestampStatus::Usable;
  result.message = input_description_ + " timestamp is usable";
  return result;
}

}  // namespace robot_self_filter_ros
