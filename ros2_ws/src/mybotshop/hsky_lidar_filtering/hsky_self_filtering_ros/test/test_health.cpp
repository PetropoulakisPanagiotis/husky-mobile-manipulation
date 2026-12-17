// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#include <gtest/gtest.h>

#include <chrono>
#include <stdexcept>
#include <string>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_updater/diagnostic_status_wrapper.hpp>
#include <rclcpp/time.hpp>
#include <std_msgs/msg/header.hpp>

#include "common/health/frame_outcome.hpp"
#include "common/health/health_tracker.hpp"
#include "common/health/timestamp_guard.hpp"

namespace
{

std::string diagnosticValue(
  const diagnostic_updater::DiagnosticStatusWrapper & status,
  const std::string & key)
{
  for (const auto & value : status.values) {
    if (value.key == key) {
      return value.value;
    }
  }
  return {};
}

TEST(TimestampGuard, ClassifiesEmptyFutureStaleAndUsableHeaders)
{
  robot_self_filter_ros::TimestampGuard guard(2.0, 0.1, "input cloud");
  const rclcpp::Time now(10, 0U, RCL_SYSTEM_TIME);
  std_msgs::msg::Header header;

  auto check = guard.check(header, now);
  EXPECT_EQ(check.status, robot_self_filter_ros::TimestampStatus::EmptyFrameId);
  EXPECT_EQ(check.message, "input cloud has empty frame_id");

  header.frame_id = "lidar";
  header.stamp.sec = 10;
  header.stamp.nanosec = 200000000U;
  check = guard.check(header, now);
  EXPECT_EQ(check.status, robot_self_filter_ros::TimestampStatus::TooFarInFuture);

  header.stamp.sec = 7;
  header.stamp.nanosec = 0U;
  check = guard.check(header, now);
  EXPECT_EQ(check.status, robot_self_filter_ros::TimestampStatus::Stale);
  EXPECT_DOUBLE_EQ(check.age_sec, 3.0);

  header.stamp.sec = 9;
  check = guard.check(header, now);
  EXPECT_TRUE(check.usable());
  EXPECT_DOUBLE_EQ(check.age_sec, 1.0);
}

TEST(TimestampGuard, ZeroMaximumAgeDisablesStaleRejection)
{
  robot_self_filter_ros::TimestampGuard guard(0.0, 0.1, "scan");
  std_msgs::msg::Header header;
  header.frame_id = "laser";
  header.stamp.sec = 1;
  const auto result = guard.check(header, rclcpp::Time(100, 0U, RCL_SYSTEM_TIME));
  EXPECT_TRUE(result.usable());
  EXPECT_DOUBLE_EQ(result.age_sec, 99.0);
}

TEST(TimestampGuard, RejectsMissingInputDescription)
{
  EXPECT_THROW(
    (void)robot_self_filter_ros::TimestampGuard(0.5, 0.1, ""),
    std::invalid_argument);
}

TEST(FrameOutcome, CarriesDispositionFailureAndDiagnosticPolicy)
{
  using robot_self_filter_ros::FrameDiagnosticPolicy;
  using robot_self_filter_ros::FrameDisposition;
  using robot_self_filter_ros::FrameFailureReason;
  using robot_self_filter_ros::FrameOutcome;

  const FrameOutcome filtered = FrameOutcome::filtered();
  EXPECT_EQ(filtered.disposition, FrameDisposition::Filtered);
  EXPECT_EQ(filtered.failure_reason, FrameFailureReason::None);
  EXPECT_TRUE(filtered.hasOutput());

  const FrameOutcome fail_open = FrameOutcome::failOpen(
    FrameFailureReason::TransformUnavailable);
  EXPECT_EQ(fail_open.disposition, FrameDisposition::FailOpen);
  EXPECT_EQ(fail_open.failure_reason, FrameFailureReason::TransformUnavailable);
  EXPECT_TRUE(fail_open.hasOutput());

  const FrameOutcome dropped = FrameOutcome::dropped(
    FrameFailureReason::MalformedInput,
    FrameDiagnosticPolicy::Deferred);
  EXPECT_EQ(dropped.disposition, FrameDisposition::Dropped);
  EXPECT_FALSE(dropped.hasOutput());
  EXPECT_FALSE(dropped.requestsImmediateDiagnosticUpdate());
}

TEST(HealthTracker, PassthroughDoesNotAdvanceSuccessAndTimeoutOverridesStatus)
{
  using Tracker = robot_self_filter_ros::HealthTracker;
  const Tracker::TimePoint start(std::chrono::seconds(10));
  const robot_self_filter_model::ModelSource model_source =
    robot_self_filter_model::UrdfModelSource {};
  Tracker tracker(
    0.5, model_source, robot_self_filter_pipeline::FilterMode::Containment, start);

  robot_self_filter_pipeline::FilterExecutionStats stats;
  stats.input_points = 10U;
  stats.output_points = 8U;
  tracker.recordFrame(
    stats, 0.1, 2.5,
    diagnostic_msgs::msg::DiagnosticStatus::OK,
    "filter output healthy", true,
    start + std::chrono::milliseconds(100));

  auto state = tracker.snapshot(start + std::chrono::milliseconds(400));
  EXPECT_EQ(state.level, diagnostic_msgs::msg::DiagnosticStatus::OK);
  EXPECT_EQ(state.message, "filter output healthy");
  EXPECT_NEAR(state.successful_output_silence_sec, 0.3, 1e-9);

  stats.passthrough = true;
  stats.fallback_reason =
    robot_self_filter_pipeline::MaskFallbackReason::IncompleteTransforms;
  tracker.recordFrame(
    stats, 0.2, 3.5,
    diagnostic_msgs::msg::DiagnosticStatus::ERROR,
    "required TF unavailable; cloud passed through", true,
    start + std::chrono::milliseconds(450));

  state = tracker.snapshot(start + std::chrono::milliseconds(700));
  EXPECT_EQ(state.level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  EXPECT_EQ(state.message, "no successfully filtered output within timeout");
  EXPECT_NEAR(state.successful_output_silence_sec, 0.6, 1e-9);

  diagnostic_updater::DiagnosticStatusWrapper diagnostic;
  tracker.populateDiagnostics(diagnostic, start + std::chrono::milliseconds(700));
  EXPECT_EQ(diagnostic.level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  EXPECT_EQ(diagnosticValue(diagnostic, "model_source"), "urdf");
  EXPECT_EQ(diagnosticValue(diagnostic, "mask_mode"), "containment");
  EXPECT_EQ(diagnosticValue(diagnostic, "input_points"), "10");
  EXPECT_EQ(diagnosticValue(diagnostic, "output_points"), "8");
  EXPECT_EQ(diagnosticValue(diagnostic, "fallback"), "incomplete_transforms");
  EXPECT_EQ(diagnosticValue(diagnostic, "tf_failure"), "True");
  EXPECT_EQ(diagnosticValue(diagnostic, "passthrough"), "True");
}

TEST(HealthTracker, ReportsIntersectionModeFromTypedConfiguration)
{
  using Tracker = robot_self_filter_ros::HealthTracker;
  const Tracker::TimePoint start(std::chrono::seconds(10));
  const robot_self_filter_model::ModelSource model_source =
    robot_self_filter_model::UrdfModelSource {};
  Tracker tracker(
    0.5, model_source, robot_self_filter_pipeline::FilterMode::Intersection, start);

  diagnostic_updater::DiagnosticStatusWrapper diagnostic;
  tracker.populateDiagnostics(diagnostic, start);

  EXPECT_EQ(diagnosticValue(diagnostic, "mask_mode"), "intersection");
}

}  // namespace
