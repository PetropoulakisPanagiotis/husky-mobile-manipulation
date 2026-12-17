// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#include "common/health/health_tracker.hpp"

#include <algorithm>
#include <cstdint>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>

namespace robot_self_filter_ros
{

HealthTracker::HealthTracker(
  const double output_timeout_sec,
  const robot_self_filter_model::ModelSource & model_source,
  const robot_self_filter_pipeline::FilterMode filter_mode,
  const TimePoint initial_time)
: output_timeout_sec_(output_timeout_sec),
  model_source_name_(robot_self_filter_model::modelSourceName(model_source)),
  filter_mode_(filter_mode),
  last_successful_output_time_(initial_time)
{
}

void HealthTracker::recordFrame(
  const robot_self_filter_pipeline::FilterExecutionStats & stats,
  double input_age_sec,
  double processing_ms,
  unsigned char level,
  const std::string & message,
  bool successful_output,
  TimePoint now)
{
  std::lock_guard<std::mutex> lock(mutex_);
  stats_ = stats;
  input_age_sec_ = input_age_sec;
  processing_ms_ = processing_ms;
  level_ = level;
  message_ = message;
  if (successful_output && !stats.passthrough) {
    last_successful_output_time_ = now;
  }
}

void HealthTracker::recordStatus(unsigned char level, const std::string & message)
{
  std::lock_guard<std::mutex> lock(mutex_);
  level_ = level;
  message_ = message;
}

HealthSnapshot HealthTracker::snapshot(TimePoint now) const
{
  HealthSnapshot result;
  std::lock_guard<std::mutex> lock(mutex_);
  result.stats = stats_;
  result.input_age_sec = input_age_sec_;
  result.processing_ms = processing_ms_;
  result.level = level_;
  result.message = message_;
  result.successful_output_silence_sec = std::max(
    0.0,
    std::chrono::duration<double>(now - last_successful_output_time_).count());
  if (result.successful_output_silence_sec > output_timeout_sec_) {
    result.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    result.message = "no successfully filtered output within timeout";
  }
  return result;
}

bool HealthTracker::isTfFailure(
  robot_self_filter_pipeline::MaskFallbackReason fallback_reason)
{
  using robot_self_filter_pipeline::MaskFallbackReason;
  return fallback_reason == MaskFallbackReason::IncompleteTransforms ||
         fallback_reason == MaskFallbackReason::SensorTfLookupFailed ||
         fallback_reason == MaskFallbackReason::OutputFrameTfLookupFailed;
}

void HealthTracker::populateDiagnostics(
  diagnostic_updater::DiagnosticStatusWrapper & status,
  TimePoint now) const
{
  const HealthSnapshot state = snapshot(now);
  status.summary(state.level, state.message);
  status.add("model_source", model_source_name_);
  status.add("mask_mode", robot_self_filter_pipeline::filterModeName(filter_mode_));
  status.add("input_points", static_cast<std::int64_t>(state.stats.input_points));
  status.add("output_points", static_cast<std::int64_t>(state.stats.output_points));
  status.add("inside_points", static_cast<std::int64_t>(state.stats.mask_inside));
  status.add("visual_surface_points", static_cast<std::int64_t>(state.stats.mask_visual_surface));
  status.add("shadow_points", static_cast<std::int64_t>(state.stats.mask_shadow));
  status.add("configured_bodies", static_cast<std::int64_t>(state.stats.configured_units));
  status.add("active_bodies", static_cast<std::int64_t>(state.stats.active_units));
  status.add(
    "fallback", robot_self_filter_pipeline::maskFallbackReasonName(state.stats.fallback_reason));
  status.add("tf_failure", isTfFailure(state.stats.fallback_reason));
  status.add("passthrough", state.stats.passthrough);
  status.add("input_age_sec", state.input_age_sec);
  status.add("processing_ms", state.processing_ms);
  status.add("successful_output_silence_sec", state.successful_output_silence_sec);
}

}  // namespace robot_self_filter_ros
