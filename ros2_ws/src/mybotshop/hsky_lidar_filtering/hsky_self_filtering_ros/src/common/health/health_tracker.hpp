// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#pragma once

#include <chrono>
#include <mutex>
#include <string>

#include <diagnostic_updater/diagnostic_status_wrapper.hpp>

#include "hsky_self_filtering_core/model/model_source.h"
#include "hsky_self_filtering_core/algorithms/filter_config.h"
#include "hsky_self_filtering_core/algorithms/filter_execution_stats.h"

namespace robot_self_filter_ros
{

struct HealthSnapshot
{
  robot_self_filter_pipeline::FilterExecutionStats stats;
  double input_age_sec = 0.0;
  double processing_ms = 0.0;
  unsigned char level = 1U;
  std::string message = "waiting for input";
  double successful_output_silence_sec = 0.0;
};

/**
 * \brief Stores common self-filter health state and emits stable diagnostics.
 *
 * A passthrough frame never advances the successful-output timestamp, even if
 * callers mistakenly mark that frame successful.
 */
class HealthTracker
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;

  explicit HealthTracker(
    double output_timeout_sec,
    const robot_self_filter_model::ModelSource & model_source,
    robot_self_filter_pipeline::FilterMode filter_mode,
    TimePoint initial_time = Clock::now());

  void recordFrame(
    const robot_self_filter_pipeline::FilterExecutionStats & stats,
    double input_age_sec,
    double processing_ms,
    unsigned char level,
    const std::string & message,
    bool successful_output,
    TimePoint now = Clock::now());

  void recordStatus(unsigned char level, const std::string & message);

  HealthSnapshot snapshot(TimePoint now = Clock::now()) const;

  void populateDiagnostics(
    diagnostic_updater::DiagnosticStatusWrapper & status,
    TimePoint now = Clock::now()) const;

private:
  static bool isTfFailure(
    robot_self_filter_pipeline::MaskFallbackReason fallback_reason);

  double output_timeout_sec_;
  std::string model_source_name_;
  robot_self_filter_pipeline::FilterMode filter_mode_;
  mutable std::mutex mutex_;
  robot_self_filter_pipeline::FilterExecutionStats stats_;
  double input_age_sec_ = 0.0;
  double processing_ms_ = 0.0;
  unsigned char level_ = 1U;
  std::string message_ = "waiting for input";
  TimePoint last_successful_output_time_;
};

}  // namespace robot_self_filter_ros
