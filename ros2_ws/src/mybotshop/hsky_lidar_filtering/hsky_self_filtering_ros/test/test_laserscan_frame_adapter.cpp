// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#include <gtest/gtest.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/buffer.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <laser_geometry/laser_geometry.hpp>
#include <rclcpp/clock.hpp>
#include <rclcpp/time.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include "frontends/laserscan/laser_projection.hpp"
#include "hsky_self_filtering_core/model/collision_body.h"
#include "hsky_self_filtering_core/model/model_source.h"
#include "hsky_self_filtering_core/algorithms/transform_provider.h"

namespace robot_self_filter_ros
{
namespace
{

class SameFrameTransformProvider final
  : public robot_self_filter_pipeline::TransformProvider
{
public:
  bool lookupTransform(
    const std::string & target_frame,
    const std::string & source_frame,
    const robot_self_filter_pipeline::TimeStamp &,
    tf2::Transform & output) const override
  {
    if (target_frame != source_frame) {
      return false;
    }
    output.setIdentity();
    return true;
  }
};

class LaserToBaseTransformProvider final
  : public robot_self_filter_pipeline::TransformProvider
{
public:
  bool lookupTransform(
    const std::string & target_frame,
    const std::string & source_frame,
    const robot_self_filter_pipeline::TimeStamp &,
    tf2::Transform & output) const override
  {
    if (target_frame == source_frame ||
      (target_frame == "base_footprint" && source_frame == "laser_frame"))
    {
      output.setIdentity();
      return true;
    }
    return false;
  }
};

class RecordingProjection final : public LaserScanProjection
{
public:
  explicit RecordingProjection(const bool throw_on_raw_projection = false)
  : throw_on_raw_projection_(throw_on_raw_projection)
  {
  }

  void projectLaser(
    const sensor_msgs::msg::LaserScan & scan,
    sensor_msgs::msg::PointCloud2 & cloud,
    const double range_cutoff,
    const int channel_options) override
  {
    ++raw_projection_calls;
    if (throw_on_raw_projection_) {
      throw std::runtime_error("injected raw projection failure");
    }
    projector_.projectLaser(scan, cloud, range_cutoff, channel_options);
  }

  void transformLaserScanToPointCloud(
    const std::string & target_frame,
    const sensor_msgs::msg::LaserScan & scan,
    sensor_msgs::msg::PointCloud2 & cloud,
    tf2::BufferCore & tf_buffer,
    const double range_cutoff,
    const int channel_options) override
  {
    ++motion_projection_calls;
    last_motion_scan = scan;
    projector_.transformLaserScanToPointCloud(
      target_frame, scan, cloud, tf_buffer, range_cutoff, channel_options);
  }

  int raw_projection_calls = 0;
  int motion_projection_calls = 0;
  sensor_msgs::msg::LaserScan last_motion_scan;

private:
  bool throw_on_raw_projection_;
  laser_geometry::LaserProjection projector_;
};

class InvalidIndexProjection final : public LaserScanProjection
{
public:
  void projectLaser(
    const sensor_msgs::msg::LaserScan & scan,
    sensor_msgs::msg::PointCloud2 & cloud,
    const double range_cutoff,
    const int channel_options) override
  {
    projector_.projectLaser(scan, cloud, range_cutoff, channel_options);
    sensor_msgs::PointCloud2Iterator<std::int32_t> index(cloud, "index");
    if (index != index.end()) {
      *index = -1;
    }
  }

  void transformLaserScanToPointCloud(
    const std::string & target_frame,
    const sensor_msgs::msg::LaserScan & scan,
    sensor_msgs::msg::PointCloud2 & cloud,
    tf2::BufferCore & tf_buffer,
    const double range_cutoff,
    const int channel_options) override
  {
    projector_.transformLaserScanToPointCloud(
      target_frame, scan, cloud, tf_buffer, range_cutoff, channel_options);
  }

private:
  laser_geometry::LaserProjection projector_;
};

sensor_msgs::msg::LaserScan makeScan(const std::string & frame = "base_footprint")
{
  sensor_msgs::msg::LaserScan scan;
  scan.header.frame_id = frame;
  scan.angle_min = -0.5F;
  scan.angle_max = 0.5F;
  scan.angle_increment = 0.5F;
  scan.range_min = 0.1F;
  scan.range_max = 20.0F;
  scan.ranges = {1.0F, 1.0F, 1.0F};
  scan.intensities = {10.0F, 20.0F, 30.0F};
  return scan;
}

robot_self_filter_model::CollisionBodies makeBoxModel(
  const std::string & frame,
  const std::array<double, 3> & minimum,
  const std::array<double, 3> & maximum)
{
  robot_self_filter_model::FrameAttachedBox box;
  box.name = "vehicle";
  box.frame_id = frame;
  box.min = minimum;
  box.max = maximum;
  return robot_self_filter_model::buildCollisionBodiesFromFrameAttachedBoxes({box});
}

class LaserScanFrameAdapterTest : public ::testing::Test
{
protected:
  LaserScanFrameAdapterTest()
  : clock_(std::make_shared<rclcpp::Clock>(RCL_ROS_TIME)),
    tf_buffer_(clock_)
  {
    tf_buffer_.setUsingDedicatedThread(true);
  }

  std::unique_ptr<LaserScanFrameAdapter> makeAdapter(
    robot_self_filter_model::CollisionBodies collisions,
    LaserScanFrameConfig config = LaserScanFrameConfig{},
    std::unique_ptr<LaserScanProjection> projection = nullptr)
  {
    robot_self_filter_pipeline::FilterConfig filter;
    return makeAdapterWithFilter(
      std::move(collisions), filter, config, std::move(projection));
  }

  std::unique_ptr<LaserScanFrameAdapter> makeAdapterWithFilter(
    robot_self_filter_model::CollisionBodies collisions,
    const robot_self_filter_pipeline::FilterConfig & filter,
    LaserScanFrameConfig config = LaserScanFrameConfig{},
    std::unique_ptr<LaserScanProjection> projection = nullptr)
  {
    if (projection) {
      return createLaserScanFrameAdapter(
        config, tf_buffer_, RCL_ROS_TIME, std::move(collisions), filter,
        transforms_, std::move(projection));
    }
    return createLaserScanFrameAdapter(
      config, tf_buffer_, RCL_ROS_TIME, std::move(collisions), filter, transforms_);
  }

  SameFrameTransformProvider transforms_;
  rclcpp::Clock::SharedPtr clock_;
  tf2_ros::Buffer tf_buffer_;
};

TEST_F(LaserScanFrameAdapterTest, RejectsMissingProjection)
{
  robot_self_filter_pipeline::FilterConfig filter;

  EXPECT_THROW(
    (void)createLaserScanFrameAdapter(
      LaserScanFrameConfig{}, tf_buffer_, RCL_ROS_TIME,
      robot_self_filter_model::CollisionBodies{}, filter, transforms_, nullptr),
    std::invalid_argument);
}

TEST_F(LaserScanFrameAdapterTest, ReconstructsBeamAndIntensityAfterCommonMask)
{
  LaserScanFrameConfig config;
  auto adapter = makeAdapter(
    makeBoxModel("base_footprint", {{0.8, -0.2, -0.1}}, {{1.2, 0.2, 0.1}}),
    config);

  const auto result = adapter->processMessage(makeScan());

  ASSERT_EQ(result.outcome.disposition, FrameDisposition::Filtered);
  EXPECT_EQ(result.outcome.failure_reason, FrameFailureReason::None);
  ASSERT_EQ(result.scan.ranges.size(), 3U);
  EXPECT_FLOAT_EQ(result.scan.ranges[0], 1.0F);
  EXPECT_TRUE(std::isinf(result.scan.ranges[1]));
  EXPECT_FLOAT_EQ(result.scan.ranges[2], 1.0F);
  EXPECT_FLOAT_EQ(result.scan.intensities[0], 10.0F);
  EXPECT_FLOAT_EQ(result.scan.intensities[1], 0.0F);
  EXPECT_FLOAT_EQ(result.scan.intensities[2], 30.0F);
  EXPECT_EQ(result.filtered_cloud.header.frame_id, "base_footprint");
  EXPECT_EQ(result.filtered_cloud.width * result.filtered_cloud.height, 2U);
  EXPECT_FALSE(result.stats.passthrough);
}

TEST_F(LaserScanFrameAdapterTest, InvalidRangeGapsRetainOriginalBeamProvenance)
{
  LaserScanFrameConfig config;
  auto adapter = makeAdapter(
    makeBoxModel("base_footprint", {{10.0, 10.0, 10.0}}, {{11.0, 11.0, 11.0}}),
    config);
  auto input = makeScan();
  input.angle_min = -1.0F;
  input.angle_max = 1.0F;
  input.angle_increment = 0.5F;
  input.ranges = {
    1.0F,
    std::numeric_limits<float>::infinity(),
    1.0F,
    std::numeric_limits<float>::quiet_NaN(),
    1.0F};
  input.intensities = {10.0F, 20.0F, 30.0F, 40.0F, 50.0F};

  const auto result = adapter->processMessage(input);

  ASSERT_EQ(result.outcome.disposition, FrameDisposition::Filtered);
  ASSERT_EQ(result.scan.ranges.size(), 5U);
  EXPECT_FLOAT_EQ(result.scan.ranges[0], 1.0F);
  EXPECT_TRUE(std::isinf(result.scan.ranges[1]));
  EXPECT_FLOAT_EQ(result.scan.ranges[2], 1.0F);
  EXPECT_TRUE(std::isinf(result.scan.ranges[3]));
  EXPECT_FLOAT_EQ(result.scan.ranges[4], 1.0F);
  EXPECT_EQ(
    result.scan.intensities,
    (std::vector<float>{10.0F, 0.0F, 30.0F, 0.0F, 50.0F}));
  EXPECT_EQ(result.filtered_cloud.width * result.filtered_cloud.height, 3U);
}

TEST_F(LaserScanFrameAdapterTest, GeometryMaskKeepsIsolatedBeamAndItsOriginalIndex)
{
  LaserScanFrameConfig config;
  auto adapter = makeAdapter(
    makeBoxModel("base_footprint", {{0.9, 0.02, -0.1}}, {{1.1, 0.08, 0.1}}),
    config);
  auto input = makeScan();
  input.angle_min = 0.0F;
  input.angle_max = 0.1F;
  input.angle_increment = 0.05F;
  input.ranges = {1.0F, 1.0F, 5.0F};

  const auto result = adapter->processMessage(input);

  ASSERT_EQ(result.outcome.disposition, FrameDisposition::Filtered);
  EXPECT_EQ(result.scan.header, input.header);
  ASSERT_EQ(result.scan.ranges.size(), input.ranges.size());
  EXPECT_FLOAT_EQ(result.scan.angle_min, input.angle_min);
  EXPECT_FLOAT_EQ(result.scan.angle_max, input.angle_max);
  EXPECT_FLOAT_EQ(result.scan.angle_increment, input.angle_increment);
  EXPECT_FLOAT_EQ(result.scan.ranges[0], 1.0F);
  EXPECT_EQ(result.scan.ranges[1], std::numeric_limits<float>::infinity());
  EXPECT_FLOAT_EQ(result.scan.ranges[2], 5.0F);
  EXPECT_EQ(result.scan.intensities, (std::vector<float>{10.0F, 0.0F, 30.0F}));
  EXPECT_EQ(result.stats.mask_inside, 1U);
  ASSERT_EQ(result.filtered_cloud.width * result.filtered_cloud.height, 2U);
  sensor_msgs::PointCloud2ConstIterator<float> x(result.filtered_cloud, "x");
  sensor_msgs::PointCloud2ConstIterator<float> y(result.filtered_cloud, "y");
  EXPECT_NEAR(*x, 1.0F, 1e-6F);
  EXPECT_NEAR(*y, 0.0F, 1e-6F);
  ++x;
  ++y;
  EXPECT_NEAR(*x, 5.0F * std::cos(input.angle_max), 1e-6F);
  EXPECT_NEAR(*y, 5.0F * std::sin(input.angle_max), 1e-6F);
}

TEST_F(LaserScanFrameAdapterTest, MotionCompensationRunsAfterFilteredScan)
{
  geometry_msgs::msg::TransformStamped fixed_transform;
  fixed_transform.header.frame_id = "odom";
  fixed_transform.child_frame_id = "base_footprint";
  fixed_transform.transform.translation.x = 0.25;
  fixed_transform.transform.rotation.w = 1.0;
  ASSERT_TRUE(tf_buffer_.setTransform(fixed_transform, "test", true));

  LaserScanFrameConfig config;
  config.motion_compensation_enabled = true;
  config.filter_frame = "base_footprint";
  config.fixed_frame = "odom";
  auto adapter = makeAdapter(
    makeBoxModel("base_footprint", {{0.8, -0.2, -0.1}}, {{1.2, 0.2, 0.1}}),
    config);
  auto input = makeScan("/base_footprint");
  input.time_increment = 0.1F;

  const auto result = adapter->processMessage(input);

  ASSERT_EQ(result.outcome.disposition, FrameDisposition::Filtered);
  EXPECT_TRUE(std::isinf(result.scan.ranges[1]));
  EXPECT_EQ(result.scan.header.frame_id, "/base_footprint");
  EXPECT_EQ(result.filtered_cloud.header.frame_id, "base_footprint");
  EXPECT_EQ(result.filtered_cloud.width * result.filtered_cloud.height, 2U);
}

TEST_F(LaserScanFrameAdapterTest, ClearsMalformedIntensityArray)
{
  LaserScanFrameConfig config;
  auto adapter = makeAdapter(
    makeBoxModel("base_footprint", {{0.8, -0.2, -0.1}}, {{1.2, 0.2, 0.1}}),
    config);
  auto scan = makeScan();
  scan.intensities.resize(2U);

  const auto result = adapter->processMessage(scan);

  ASSERT_EQ(result.outcome.disposition, FrameDisposition::Filtered);
  EXPECT_TRUE(result.scan.intensities.empty());
}

TEST_F(LaserScanFrameAdapterTest, ModelTransformFallbackRetainsStatsWithoutRawOutput)
{
  LaserScanFrameConfig config;
  auto adapter = makeAdapter(
    makeBoxModel("missing_model_frame", {{0.0, 0.0, 0.0}}, {{1.0, 1.0, 1.0}}),
    config);
  const auto input = makeScan();

  const auto result = adapter->processMessage(input);

  ASSERT_EQ(result.outcome.disposition, FrameDisposition::FailOpen);
  EXPECT_EQ(
    result.outcome.failure_reason,
    FrameFailureReason::RequiredStateUnavailable);
  EXPECT_TRUE(result.scan.ranges.empty());
  EXPECT_TRUE(result.filtered_cloud.data.empty());
  EXPECT_TRUE(result.stats.passthrough);
  EXPECT_EQ(result.message, "required model TF unavailable; scan suppressed");
  EXPECT_EQ(
    result.stats.fallback_reason,
    robot_self_filter_pipeline::MaskFallbackReason::IncompleteTransforms);
}

TEST_F(LaserScanFrameAdapterTest, IntersectionSensorTfFallbackRetainsStatsWithoutRawOutput)
{
  LaserScanFrameConfig config;
  robot_self_filter_pipeline::FilterConfig filter;
  filter.mode = robot_self_filter_pipeline::FilterMode::Intersection;
  filter.intersection.sensor_frame = "missing_sensor";
  auto adapter = makeAdapterWithFilter(
    makeBoxModel(
      "base_footprint", {{10.0, 10.0, 10.0}}, {{11.0, 11.0, 11.0}}),
    filter, config);
  const auto input = makeScan();

  const auto result = adapter->processMessage(input);

  ASSERT_EQ(result.outcome.disposition, FrameDisposition::FailOpen);
  EXPECT_EQ(
    result.outcome.failure_reason,
    FrameFailureReason::RequiredStateUnavailable);
  EXPECT_TRUE(result.scan.ranges.empty());
  EXPECT_TRUE(result.filtered_cloud.data.empty());
  EXPECT_TRUE(result.stats.passthrough);
  EXPECT_EQ(
    result.stats.fallback_reason,
    robot_self_filter_pipeline::MaskFallbackReason::SensorTfLookupFailed);
  EXPECT_EQ(result.message, "required sensor TF unavailable; scan suppressed");
}

TEST_F(LaserScanFrameAdapterTest, MissingInputTransformRetainsStatsWithoutRawOutput)
{
  LaserScanFrameConfig config;
  config.tf_timeout = std::chrono::nanoseconds::zero();
  auto projection = std::make_unique<RecordingProjection>();
  RecordingProjection * const projection_observer = projection.get();
  auto adapter = makeAdapter(
    makeBoxModel("base_footprint", {{0.0, 0.0, 0.0}}, {{1.0, 1.0, 1.0}}),
    config, std::move(projection));
  const auto input = makeScan("laser_frame");

  const auto result = adapter->processMessage(input);

  ASSERT_EQ(result.outcome.disposition, FrameDisposition::FailOpen);
  EXPECT_EQ(
    result.outcome.failure_reason,
    FrameFailureReason::RequiredStateUnavailable);
  EXPECT_TRUE(result.scan.ranges.empty());
  EXPECT_TRUE(result.filtered_cloud.data.empty());
  EXPECT_TRUE(result.stats.passthrough);
  EXPECT_EQ(result.message, "required input-to-filter TF unavailable; scan suppressed");
  EXPECT_EQ(projection_observer->raw_projection_calls, 1);
  EXPECT_EQ(projection_observer->motion_projection_calls, 0);
}

TEST_F(LaserScanFrameAdapterTest, MissingMotionTransformRetainsRuntimeStatsWithoutRawOutput)
{
  LaserScanFrameConfig config;
  config.motion_compensation_enabled = true;
  config.fixed_frame = "odom";
  config.tf_timeout = std::chrono::nanoseconds::zero();
  auto projection = std::make_unique<RecordingProjection>();
  RecordingProjection * const projection_observer = projection.get();
  auto adapter = makeAdapter(
    makeBoxModel("base_footprint", {{10.0, 10.0, 10.0}}, {{11.0, 11.0, 11.0}}),
    config, std::move(projection));
  auto input = makeScan();
  input.time_increment = 0.1F;

  const auto result = adapter->processMessage(input);

  ASSERT_EQ(result.outcome.disposition, FrameDisposition::FailOpen);
  EXPECT_EQ(result.outcome.failure_reason, FrameFailureReason::TransformUnavailable);
  EXPECT_TRUE(result.scan.ranges.empty());
  EXPECT_TRUE(result.filtered_cloud.data.empty());
  EXPECT_EQ(projection_observer->raw_projection_calls, 1);
  EXPECT_EQ(projection_observer->motion_projection_calls, 0);
  EXPECT_TRUE(result.stats.passthrough);
  EXPECT_EQ(result.stats.active_units, 1U);
  EXPECT_EQ(result.stats.output_points, 3U);
  EXPECT_EQ(
    result.stats.fallback_reason,
    robot_self_filter_pipeline::MaskFallbackReason::OutputFrameTfLookupFailed);
}

TEST_F(LaserScanFrameAdapterTest, CanonicalTransformUsesBorrowedHostProvider)
{
  LaserScanFrameConfig config;
  robot_self_filter_pipeline::FilterConfig filter;
  LaserToBaseTransformProvider host_transforms;
  auto adapter = createLaserScanFrameAdapter(
    config, tf_buffer_, RCL_ROS_TIME,
    makeBoxModel(
      "base_footprint", {{10.0, 10.0, 10.0}}, {{11.0, 11.0, 11.0}}),
    filter, host_transforms);
  const auto input = makeScan("/laser_frame");

  const auto result = adapter->processMessage(input);

  ASSERT_EQ(result.outcome.disposition, FrameDisposition::Filtered);
  EXPECT_EQ(result.scan, input);
  EXPECT_EQ(result.filtered_cloud.header.frame_id, "base_footprint");
}

TEST_F(LaserScanFrameAdapterTest, RawProjectionFailureIsDroppedWithoutEscaping)
{
  LaserScanFrameConfig config;
  auto projection = std::make_unique<RecordingProjection>(true);
  RecordingProjection * const projection_observer = projection.get();
  auto adapter = makeAdapter(
    makeBoxModel("base_footprint", {{10.0, 10.0, 10.0}}, {{11.0, 11.0, 11.0}}),
    config, std::move(projection));

  LaserScanFrameResult result;
  EXPECT_NO_THROW(
    result = adapter->processMessage(makeScan()));

  EXPECT_EQ(result.outcome.disposition, FrameDisposition::Dropped);
  EXPECT_EQ(result.outcome.failure_reason, FrameFailureReason::ProjectionFailed);
  EXPECT_NE(result.message.find("LaserScan projection failed"), std::string::npos);
  EXPECT_NE(result.message.find("injected raw projection failure"), std::string::npos);
  EXPECT_EQ(projection_observer->raw_projection_calls, 1);
  EXPECT_EQ(projection_observer->motion_projection_calls, 0);
}

TEST_F(LaserScanFrameAdapterTest, MalformedProjectionIsDroppedWithoutEscaping)
{
  LaserScanFrameConfig config;
  auto adapter = makeAdapter(
    makeBoxModel("base_footprint", {{10.0, 10.0, 10.0}}, {{11.0, 11.0, 11.0}}),
    config, std::make_unique<InvalidIndexProjection>());

  LaserScanFrameResult result;
  EXPECT_NO_THROW(
    result = adapter->processMessage(makeScan()));

  EXPECT_EQ(result.outcome.disposition, FrameDisposition::Dropped);
  EXPECT_EQ(result.outcome.failure_reason, FrameFailureReason::ProjectionFailed);
  EXPECT_NE(result.message.find("invalid beam index"), std::string::npos);
}

TEST_F(LaserScanFrameAdapterTest, MalformedScansAreDeferredDrops)
{
  LaserScanFrameConfig config;
  auto adapter = makeAdapter(
    makeBoxModel("base_footprint", {{10.0, 10.0, 10.0}}, {{11.0, 11.0, 11.0}}),
    config);

  auto malformed = makeScan();
  malformed.ranges.clear();
  auto result = adapter->processMessage(malformed);
  EXPECT_EQ(result.outcome.disposition, FrameDisposition::Dropped);
  EXPECT_EQ(result.outcome.failure_reason, FrameFailureReason::MalformedInput);
  EXPECT_EQ(result.outcome.diagnostic_policy, FrameDiagnosticPolicy::Deferred);

  malformed = makeScan();
  malformed.angle_min = std::numeric_limits<float>::quiet_NaN();
  result = adapter->processMessage(malformed);
  EXPECT_EQ(result.outcome.disposition, FrameDisposition::Dropped);
  EXPECT_EQ(result.outcome.failure_reason, FrameFailureReason::MalformedInput);
  EXPECT_EQ(result.outcome.diagnostic_policy, FrameDiagnosticPolicy::Deferred);
}

}  // namespace
}  // namespace robot_self_filter_ros
