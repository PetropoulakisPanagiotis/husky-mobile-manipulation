// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#include "frontends/pointcloud/pointcloud_frame_adapter.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/msg/point_field.hpp>

#include "frontends/pointcloud/pointcloud_types.hpp"
#include "common/pointcloud_message.hpp"
#include "hsky_self_filtering_core/algorithms/first_point_voxel_downsampler.h"
#include "hsky_self_filtering_core/pipeline/self_filter_frame_pipeline.h"

namespace robot_self_filter_ros
{
namespace
{

// Build the public output from the original ROS message, not
// from a decoded PCL cloud. Each mask entry addresses one input point in
// row-major order. Copying the complete point_step bytes preserves sensor-only
// fields and record padding bit-for-bit. The result is deliberately compact
// (height=1), so organized row padding is not copied.
bool buildPointCloud2FromMask(
  const sensor_msgs::msg::PointCloud2 & input,
  const std::vector<std::uint8_t> & keep_mask,
  sensor_msgs::msg::PointCloud2 & output)
{
  const std::size_t width = input.width;
  const std::size_t height = input.height;
  const std::size_t point_count = width * height;
  if (keep_mask.size() != point_count) {
    return false;
  }
  // Values are already binary: validated pipeline output or a locally generated voxel mask.
  const std::size_t kept_count = static_cast<std::size_t>(
    std::count(
      keep_mask.begin(), keep_mask.end(),
      std::uint8_t{1}));
  if (kept_count > std::numeric_limits<std::uint32_t>::max() ||
    kept_count > std::numeric_limits<std::size_t>::max() / input.point_step ||
    kept_count * input.point_step > std::numeric_limits<std::uint32_t>::max())
  {
    return false;
  }

  const std::uint32_t output_width = static_cast<std::uint32_t>(kept_count);
  const std::uint32_t output_row_step = output_width * input.point_step;
  std::vector<std::uint8_t> selected_data(static_cast<std::size_t>(output_row_step));

  std::size_t destination_offset = 0U;
  for (std::size_t index = 0U; index < point_count; ++index) {
    if (keep_mask[index] == std::uint8_t{0}) {
      continue;
    }
    const std::size_t row = index / width;
    const std::size_t column = index % width;
    const std::size_t source_offset =
      row * static_cast<std::size_t>(input.row_step) + column * input.point_step;
    std::copy_n(
      input.data.begin() + static_cast<std::ptrdiff_t>(source_offset),
      input.point_step,
      selected_data.begin() + static_cast<std::ptrdiff_t>(destination_offset));
    destination_offset += input.point_step;
  }

  output.header = input.header;
  output.height = 1U;
  output.width = output_width;
  output.fields = input.fields;
  output.is_bigendian = input.is_bigendian;
  output.point_step = input.point_step;
  output.row_step = output_row_step;
  output.data = std::move(selected_data);
  output.is_dense = input.is_dense;
  return true;
}

// Point-type-specific implementations remain private behind the adapter factory.

template<typename PointT>
class TypedPointCloudFrameAdapter final : public PointCloudFrameAdapter
{
public:
  using Cloud = pcl::PointCloud<PointT>;

  TypedPointCloudFrameAdapter(
    robot_self_filter_model::CollisionBodies collision_bodies,
    const robot_self_filter_pipeline::FilterConfig & filter_config,
    const PointCloudFrameConfig & frame_config,
    const robot_self_filter_pipeline::TransformProvider & transform_provider,
    std::unique_ptr<robot_self_filter_model::VisualRayModel> visual_model)
  : frame_pipeline_(
      std::move(collision_bodies), filter_config,
      frame_config.filter_frame, transform_provider, std::move(visual_model)),
    downsampling_enabled_(frame_config.downsampling_enabled),
    first_point_voxel_({frame_config.downsampling_leaf_size, frame_config.downsampling_min_points})
  {}

  PointCloudFrameResult processMessage(
    const sensor_msgs::msg::PointCloud2 & input_cloud) override
  {
    if (!isValidPointCloud2XyzLayout(input_cloud)) {
      return failure(FrameFailureReason::InputDecodeFailed);
    }

    Cloud decoded_cloud;
    try {
      pcl::fromROSMsg(input_cloud, decoded_cloud);
    } catch (const std::exception & exception) {
      return failure(
        FrameFailureReason::InputDecodeFailed,
        std::string("input cloud decode failed: ") + exception.what());
    } catch (...) {
      return failure(FrameFailureReason::UnexpectedException);
    }

    robot_self_filter_pipeline::SelfFilterFrameInput<PointT> frame_input;
    frame_input.frame_header.frame_id = input_cloud.header.frame_id;
    frame_input.frame_header.time_stamp.sec =
      static_cast<std::int64_t>(input_cloud.header.stamp.sec);
    frame_input.frame_header.time_stamp.nanosec = input_cloud.header.stamp.nanosec;
    frame_input.cloud = std::move(decoded_cloud);

    robot_self_filter_pipeline::SelfFilterFrameResult<PointT> frame_result;
    try {
      frame_result = frame_pipeline_.processFrame(frame_input);
    } catch (const std::exception & exception) {
      return failure(
        FrameFailureReason::UnexpectedException,
        std::string("self-filter frame pipeline threw an exception: ") + exception.what());
    } catch (...) {
      return failure(FrameFailureReason::UnexpectedException);
    }

    PointCloudFrameResult result;
    result.stats = frame_result.stats;
    if (frame_result.passthrough()) {
      result.outcome = FrameOutcome::failOpen();
      result.message = "required TF unavailable; cloud suppressed";
      return result;
    }
    if (!frame_result.filtered()) {
      return failure(
        FrameFailureReason::PipelineFailed,
        frame_result.message);
    }

    try {
      if (!buildPointCloud2FromMask(
          input_cloud, frame_result.keep_mask, result.points_filtered))
      {
        return failure(FrameFailureReason::OutputEncodeFailed);
      }

      if (downsampling_enabled_) {
        const auto voxel_keep = first_point_voxel_.selectMask(
          frame_input.cloud, frame_result.source_to_filter, frame_result.keep_mask);
        if (!buildPointCloud2FromMask(input_cloud, voxel_keep, result.points_downsampled)) {
          return failure(FrameFailureReason::OutputEncodeFailed);
        }
      } else {
        result.points_downsampled = result.points_filtered;
      }
      result.outcome = FrameOutcome::filtered();
      result.message = "filter output healthy";
      return result;
    } catch (const std::exception & exception) {
      return failure(
        FrameFailureReason::OutputEncodeFailed,
        std::string("output cloud encode failed: ") + exception.what());
    } catch (...) {
      return failure(FrameFailureReason::UnexpectedException);
    }
  }

private:
  static PointCloudFrameResult failure(
    const FrameFailureReason reason,
    const std::string & message = std::string())
  {
    PointCloudFrameResult result;
    result.outcome = FrameOutcome::dropped(reason);
    result.message = message.empty() ? frameFailureReasonName(reason) : message;
    return result;
  }

  robot_self_filter_pipeline::SelfFilterFramePipeline<PointT> frame_pipeline_;
  const bool downsampling_enabled_;
  robot_self_filter_pipeline::FirstPointVoxelDownsampler first_point_voxel_;
};

}  // namespace

std::unique_ptr<PointCloudFrameAdapter> createPointCloudFrameAdapter(
  PointType point_type,
  robot_self_filter_model::CollisionBodies collision_bodies,
  const robot_self_filter_pipeline::FilterConfig & filter_config,
  const PointCloudFrameConfig & frame_config,
  const robot_self_filter_pipeline::TransformProvider & transform_provider,
  std::unique_ptr<robot_self_filter_model::VisualRayModel> visual_model)
{
  switch (point_type) {
    case PointType::XYZ:
      return std::make_unique<TypedPointCloudFrameAdapter<pcl::PointXYZ>>(
        std::move(collision_bodies), filter_config, frame_config,
        transform_provider, std::move(visual_model));
    case PointType::XYZRGB:
      return std::make_unique<TypedPointCloudFrameAdapter<pcl::PointXYZRGB>>(
        std::move(collision_bodies), filter_config, frame_config,
        transform_provider, std::move(visual_model));
    case PointType::XYZIR:
      return std::make_unique<TypedPointCloudFrameAdapter<PointXYZIR>>(
        std::move(collision_bodies), filter_config, frame_config,
        transform_provider, std::move(visual_model));
    case PointType::OUSTER:
      return std::make_unique<TypedPointCloudFrameAdapter<PointOuster>>(
        std::move(collision_bodies), filter_config, frame_config,
        transform_provider, std::move(visual_model));
    case PointType::HESAI:
      return std::make_unique<TypedPointCloudFrameAdapter<PointHesai>>(
        std::move(collision_bodies), filter_config, frame_config,
        transform_provider, std::move(visual_model));
    case PointType::ROBOSENSE:
      return std::make_unique<TypedPointCloudFrameAdapter<PointRobosense>>(
        std::move(collision_bodies), filter_config, frame_config,
        transform_provider, std::move(visual_model));
    case PointType::PANDAR:
      return std::make_unique<TypedPointCloudFrameAdapter<PointPandar>>(
        std::move(collision_bodies), filter_config, frame_config,
        transform_provider, std::move(visual_model));
    default:
      throw std::invalid_argument("Unsupported PointCloud point type");
  }
}

}  // namespace robot_self_filter_ros
