// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#pragma once

namespace robot_self_filter_ros
{

/// Common processing disposition shared by every ROS message frontend.
enum class FrameDisposition
{
  Filtered,
  FailOpen,
  Dropped,
};

/// Typed reason associated with a non-filtered frame outcome.
enum class FrameFailureReason
{
  None,
  NullInput,
  TimestampRejected,
  MalformedInput,
  InputDecodeFailed,
  ProjectionFailed,
  PipelineFailed,
  OutputEncodeFailed,
  RequiredStateUnavailable,
  TransformUnavailable,
  CallbackException,
  UnexpectedException,
};

/// Whether diagnostics should be published immediately for this outcome.
enum class FrameDiagnosticPolicy
{
  Immediate,
  Deferred,
};

/**
 * \brief Message-independent result metadata carried beside typed output payloads.
 *
 * Frontends use this contract to decide whether output exists and whether a
 * dropped frame warrants an immediate diagnostic update. Message-specific data
 * remains in PointCloudFrameResult and LaserScanFrameResult.
 */
struct FrameOutcome
{
  FrameDisposition disposition = FrameDisposition::Dropped;
  FrameFailureReason failure_reason = FrameFailureReason::UnexpectedException;
  FrameDiagnosticPolicy diagnostic_policy = FrameDiagnosticPolicy::Immediate;

  static constexpr FrameOutcome filtered() noexcept
  {
    return {
      FrameDisposition::Filtered,
      FrameFailureReason::None,
      FrameDiagnosticPolicy::Immediate};
  }

  static constexpr FrameOutcome failOpen(
    FrameFailureReason reason = FrameFailureReason::RequiredStateUnavailable) noexcept
  {
    return {
      FrameDisposition::FailOpen,
      reason,
      FrameDiagnosticPolicy::Immediate};
  }

  static constexpr FrameOutcome dropped(
    FrameFailureReason reason,
    FrameDiagnosticPolicy policy = FrameDiagnosticPolicy::Immediate) noexcept
  {
    return {FrameDisposition::Dropped, reason, policy};
  }

  constexpr bool hasOutput() const noexcept {return disposition != FrameDisposition::Dropped;}

  constexpr bool requestsImmediateDiagnosticUpdate() const noexcept
  {
    return diagnostic_policy == FrameDiagnosticPolicy::Immediate;
  }
};

constexpr const char * frameFailureReasonName(const FrameFailureReason reason) noexcept
{
  switch (reason) {
    case FrameFailureReason::None:
      return "none";
    case FrameFailureReason::NullInput:
      return "null_input";
    case FrameFailureReason::TimestampRejected:
      return "timestamp_rejected";
    case FrameFailureReason::MalformedInput:
      return "malformed_input";
    case FrameFailureReason::InputDecodeFailed:
      return "input_cloud_decode_failed";
    case FrameFailureReason::ProjectionFailed:
      return "projection_failed";
    case FrameFailureReason::PipelineFailed:
      return "filter_pipeline_failed";
    case FrameFailureReason::OutputEncodeFailed:
      return "output_cloud_encode_failed";
    case FrameFailureReason::RequiredStateUnavailable:
      return "required_state_unavailable";
    case FrameFailureReason::TransformUnavailable:
      return "transform_unavailable";
    case FrameFailureReason::CallbackException:
      return "callback_exception";
    case FrameFailureReason::UnexpectedException:
      return "unexpected_exception";
    default:
      return "unknown";
  }
}

}  // namespace robot_self_filter_ros
