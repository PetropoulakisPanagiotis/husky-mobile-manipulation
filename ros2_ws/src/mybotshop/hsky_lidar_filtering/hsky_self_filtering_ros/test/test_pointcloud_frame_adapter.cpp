#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <tf2_ros/buffer.h>

#include "common/tf/ros2_transform_provider.hpp"
#include "frontends/pointcloud/pointcloud_frame_adapter.hpp"
#include "frontends/pointcloud/pointcloud_types.hpp"
#include "hsky_self_filtering_core/geometry/shape.h"
#include "hsky_self_filtering_core/geometry/body_factory.h"
#include "hsky_self_filtering_core/model/collision_body.h"

namespace
{

class PointCloudFrameAdapterTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite()
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  static robot_self_filter_model::CollisionBodies makeSphereModel()
  {
    const robot_self_filter_geometry::Sphere shape(1.0);
    robot_self_filter_model::CollisionBody collision_body;
    collision_body.parent_frame = "body_link";
    collision_body.body = robot_self_filter_geometry::createBodyFromShape(shape);

    robot_self_filter_model::CollisionBodies collision_bodies;
    collision_bodies.push_back(std::move(collision_body));
    return collision_bodies;
  }

  static void setTransform(
    tf2_ros::Buffer & buffer,
    const std::string & target_frame,
    const std::string & source_frame,
    double x = 0.0,
    double y = 0.0,
    double z = 0.0)
  {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = target_frame;
    transform.child_frame_id = source_frame;
    transform.transform.translation.x = x;
    transform.transform.translation.y = y;
    transform.transform.translation.z = z;
    transform.transform.rotation.w = 1.0;
    ASSERT_TRUE(buffer.setTransform(transform, "test", true));
  }

  std::unique_ptr<robot_self_filter_ros::PointCloudFrameAdapter> makeAdapter(
    robot_self_filter_ros::PointType point_type,
    robot_self_filter_model::CollisionBodies model,
    const robot_self_filter_pipeline::FilterConfig & filter_config,
    const robot_self_filter_ros::PointCloudFrameConfig & frame_config,
    tf2_ros::Buffer & buffer,
    rcl_clock_type_t clock_type)
  {
    transform_provider_ = std::make_unique<robot_self_filter_ros::Ros2TransformProvider>(
      buffer, clock_type, std::chrono::milliseconds(100));
    return robot_self_filter_ros::createPointCloudFrameAdapter(
      point_type, std::move(model), filter_config,
      frame_config,
      *transform_provider_);
  }

  static sensor_msgs::msg::PointCloud2 makeXyzCloud(
    const std::vector<pcl::PointXYZ> & points,
    const std::string & frame = "base_link")
  {
    pcl::PointCloud<pcl::PointXYZ> cloud;
    cloud.points.assign(points.begin(), points.end());
    cloud.width = static_cast<std::uint32_t>(points.size());
    cloud.height = 1U;
    cloud.is_dense = true;
    sensor_msgs::msg::PointCloud2 message;
    pcl::toROSMsg(cloud, message);
    message.header.frame_id = frame;
    return message;
  }

  static sensor_msgs::msg::PointCloud2 makeTwoPointOusterCloud(
    const std::string & frame = "base_link")
  {
    pcl::PointCloud<robot_self_filter_ros::PointOuster> cloud;
    robot_self_filter_ros::PointOuster inside{};
    inside.x = 0.25F;
    inside.intensity = 11.0F;
    inside.t = 101U;
    inside.ring = 7U;

    robot_self_filter_ros::PointOuster outside{};
    outside.x = 2.0F;
    outside.y = 0.1F;
    outside.z = 0.2F;
    outside.intensity = 22.0F;
    outside.t = 202U;
    outside.reflectivity = 33U;
    outside.ring = 1023U;
    outside.ambient = 44U;
    outside.range = 55U;
    cloud.points = {inside, outside};
    cloud.width = 2U;
    cloud.height = 1U;
    cloud.is_dense = true;

    sensor_msgs::msg::PointCloud2 message;
    pcl::toROSMsg(cloud, message);
    message.header.frame_id = frame;
    message.header.stamp.sec = 12;
    message.header.stamp.nanosec = 345U;
    return message;
  }

  static sensor_msgs::msg::PointCloud2 makeCleanupOusterCloud()
  {
    pcl::PointCloud<robot_self_filter_ros::PointOuster> cloud;
    robot_self_filter_ros::PointOuster voxel_a{};
    voxel_a.x = 2.01F;
    voxel_a.z = 0.20F;
    voxel_a.intensity = 10.0F;
    voxel_a.t = 101U;
    voxel_a.reflectivity = 11U;
    voxel_a.ring = 12U;
    voxel_a.ambient = 13U;
    voxel_a.range = 14U;
    robot_self_filter_ros::PointOuster voxel_b{};
    voxel_b.x = 2.02F;
    voxel_b.z = 0.20F;
    voxel_b.intensity = 20.0F;
    voxel_b.t = 201U;
    voxel_b.reflectivity = 21U;
    voxel_b.ring = 22U;
    voxel_b.ambient = 23U;
    voxel_b.range = 24U;
    robot_self_filter_ros::PointOuster above_height{};
    above_height.x = 2.0F;
    above_height.z = 2.10F;
    robot_self_filter_ros::PointOuster outside_roi{};
    outside_roi.x = 5.10F;
    outside_roi.z = 1.0F;
    cloud.points = {voxel_a, voxel_b, above_height, outside_roi};
    cloud.width = 4U;
    cloud.height = 1U;
    cloud.is_dense = true;

    sensor_msgs::msg::PointCloud2 message;
    pcl::toROSMsg(cloud, message);
    message.header.frame_id = "base_link";
    message.header.stamp.sec = 21;
    message.header.stamp.nanosec = 987U;
    return message;
  }

  std::unique_ptr<robot_self_filter_ros::Ros2TransformProvider> transform_provider_;
};

TEST_F(PointCloudFrameAdapterTest, FiltersValidCloud)
{
  auto clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer buffer(clock);
  buffer.setUsingDedicatedThread(true);
  setTransform(buffer, "base_link", "body_link");
  robot_self_filter_pipeline::FilterConfig filter_config;
  robot_self_filter_ros::PointCloudFrameConfig frame_config;
  frame_config.downsampling_min_points = 1U;
  frame_config.filter_frame = "base_link";
  auto adapter = makeAdapter(
    robot_self_filter_ros::PointType::XYZ, makeSphereModel(), filter_config,
    frame_config, buffer, clock->get_clock_type());

  const auto input = makeXyzCloud(
    {
      pcl::PointXYZ(0.0F, 0.0F, 0.0F),
      pcl::PointXYZ(2.0F, 0.0F, 0.0F)});
  const auto result = adapter->processMessage(input);

  ASSERT_EQ(
    result.outcome.disposition,
    robot_self_filter_ros::FrameDisposition::Filtered);
  EXPECT_EQ(
    result.outcome.failure_reason,
    robot_self_filter_ros::FrameFailureReason::None);
  EXPECT_FALSE(result.stats.passthrough);
  EXPECT_EQ(result.stats.mask_inside, 1U);
  EXPECT_EQ(result.points_filtered.width, 1U);
  EXPECT_EQ(result.points_downsampled.width, 1U);
}

TEST_F(PointCloudFrameAdapterTest, RejectsCloudWithoutXyzFields)
{
  auto clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer buffer(clock);
  robot_self_filter_pipeline::FilterConfig filter_config;
  auto adapter = makeAdapter(
    robot_self_filter_ros::PointType::XYZ, makeSphereModel(), filter_config,
    robot_self_filter_ros::PointCloudFrameConfig{}, buffer, clock->get_clock_type());
  sensor_msgs::msg::PointCloud2 invalid;
  invalid.header.frame_id = "base_link";

  const auto result = adapter->processMessage(invalid);

  EXPECT_EQ(
    result.outcome.failure_reason,
    robot_self_filter_ros::FrameFailureReason::InputDecodeFailed);
  EXPECT_FALSE(result.outcome.hasOutput());
  EXPECT_EQ(result.stats.input_points, 0U);
}

TEST_F(PointCloudFrameAdapterTest, RejectsMalformedPointCloud2LayoutBeforeDecode)
{
  auto clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer buffer(clock);
  robot_self_filter_pipeline::FilterConfig filter_config;
  auto adapter = makeAdapter(
    robot_self_filter_ros::PointType::XYZ, makeSphereModel(), filter_config,
    robot_self_filter_ros::PointCloudFrameConfig{}, buffer, clock->get_clock_type());
  const auto valid = makeXyzCloud({pcl::PointXYZ(1.0F, 2.0F, 3.0F)});

  auto wrong_datatype = valid;
  wrong_datatype.fields.front().datatype = sensor_msgs::msg::PointField::FLOAT64;
  auto bad_row_step = valid;
  bad_row_step.row_step = bad_row_step.point_step - 1U;
  auto truncated = valid;
  truncated.data.pop_back();

  for (const auto * malformed : {&wrong_datatype, &bad_row_step, &truncated}) {
    const auto result = adapter->processMessage(*malformed);
    EXPECT_EQ(
      result.outcome.failure_reason,
      robot_self_filter_ros::FrameFailureReason::InputDecodeFailed);
    EXPECT_FALSE(result.outcome.hasOutput());
  }
}

TEST_F(PointCloudFrameAdapterTest, RejectsDuplicateXyzFieldBeforeDecode)
{
  auto clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer buffer(clock);
  robot_self_filter_pipeline::FilterConfig filter_config;
  auto adapter = makeAdapter(
    robot_self_filter_ros::PointType::XYZ, makeSphereModel(), filter_config,
    robot_self_filter_ros::PointCloudFrameConfig{}, buffer, clock->get_clock_type());
  auto duplicate_x = makeXyzCloud({pcl::PointXYZ(1.0F, 2.0F, 3.0F)});
  duplicate_x.fields.push_back(duplicate_x.fields.front());

  const auto result = adapter->processMessage(duplicate_x);

  EXPECT_EQ(
    result.outcome.failure_reason,
    robot_self_filter_ros::FrameFailureReason::InputDecodeFailed);
  EXPECT_FALSE(result.outcome.hasOutput());
}

TEST_F(PointCloudFrameAdapterTest, RejectsUnsupportedPointTypeAtFactoryBoundary)
{
  auto clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer buffer(clock);
  robot_self_filter_pipeline::FilterConfig filter_config;

  EXPECT_THROW(
    (void)makeAdapter(
      static_cast<robot_self_filter_ros::PointType>(999),
      makeSphereModel(), filter_config,
      robot_self_filter_ros::PointCloudFrameConfig{},
      buffer, clock->get_clock_type()),
    std::invalid_argument);
}

TEST_F(PointCloudFrameAdapterTest, DownsamplingPreservesSupportedOusterFields)
{
  auto clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer buffer(clock);
  buffer.setUsingDedicatedThread(true);
  setTransform(buffer, "base_link", "body_link");
  robot_self_filter_pipeline::FilterConfig filter_config;
  robot_self_filter_ros::PointCloudFrameConfig frame_config;
  frame_config.downsampling_min_points = 1U;
  frame_config.filter_frame = "base_link";
  auto adapter = makeAdapter(
    robot_self_filter_ros::PointType::OUSTER, makeSphereModel(), filter_config,
    frame_config, buffer, clock->get_clock_type());

  pcl::PointCloud<robot_self_filter_ros::PointOuster> cloud;
  robot_self_filter_ros::PointOuster point{};
  point.x = 2.0F;
  point.y = 2.0F;
  point.z = 3.0F;
  point.intensity = 4.0F;
  point.t = 5U;
  point.reflectivity = 6U;
  point.ring = 1023U;
  point.ambient = 8U;
  point.range = 9U;
  cloud.points = {point};
  cloud.width = 1U;
  cloud.height = 1U;
  sensor_msgs::msg::PointCloud2 input;
  pcl::toROSMsg(cloud, input);
  input.header.frame_id = "base_link";

  const auto result = adapter->processMessage(input);

  ASSERT_TRUE(result.outcome.hasOutput());
  const auto ring_field = std::find_if(
    result.points_downsampled.fields.begin(), result.points_downsampled.fields.end(),
    [](const sensor_msgs::msg::PointField & field) {return field.name == "ring";});
  ASSERT_NE(ring_field, result.points_downsampled.fields.end());
  EXPECT_EQ(ring_field->datatype, sensor_msgs::msg::PointField::UINT16);
  pcl::PointCloud<robot_self_filter_ros::PointOuster> decoded;
  pcl::fromROSMsg(result.points_downsampled, decoded);
  ASSERT_EQ(decoded.size(), 1U);
  EXPECT_FLOAT_EQ(decoded.front().intensity, 4.0F);
  EXPECT_EQ(decoded.front().t, 5U);
  EXPECT_EQ(decoded.front().reflectivity, 6U);
  EXPECT_EQ(decoded.front().ring, 1023U);
  EXPECT_EQ(decoded.front().ambient, 8U);
  EXPECT_EQ(decoded.front().range, 9U);
}

TEST_F(PointCloudFrameAdapterTest, FullCloudPreservesIsolatedRecordRemovedByMinimumVoxelCount)
{
  auto clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer buffer(clock);
  buffer.setUsingDedicatedThread(true);
  setTransform(buffer, "base_link", "body_link");
  robot_self_filter_pipeline::FilterConfig filter_config;
  robot_self_filter_ros::PointCloudFrameConfig frame_config;
  frame_config.filter_frame = "base_link";
  auto adapter = makeAdapter(
    robot_self_filter_ros::PointType::OUSTER, makeSphereModel(), filter_config,
    frame_config, buffer, clock->get_clock_type());
  const auto input = makeTwoPointOusterCloud();
  const std::size_t second_offset = input.point_step;
  const std::vector<std::uint8_t> expected_record(
    input.data.begin() + static_cast<std::ptrdiff_t>(second_offset),
    input.data.begin() + static_cast<std::ptrdiff_t>(second_offset + input.point_step));

  const auto result = adapter->processMessage(input);

  ASSERT_TRUE(result.outcome.hasOutput());
  EXPECT_FALSE(result.stats.passthrough);
  EXPECT_EQ(result.stats.mask_inside, 1U);
  EXPECT_EQ(result.points_downsampled.width, 0U);
  EXPECT_EQ(result.points_filtered.header, input.header);
  EXPECT_EQ(result.points_filtered.fields, input.fields);
  EXPECT_EQ(result.points_filtered.is_bigendian, input.is_bigendian);
  EXPECT_EQ(result.points_filtered.is_dense, input.is_dense);
  EXPECT_EQ(result.points_filtered.point_step, input.point_step);
  EXPECT_EQ(
    result.points_filtered.row_step,
    result.points_filtered.width * result.points_filtered.point_step);
  EXPECT_EQ(result.points_filtered.width, 1U);
  EXPECT_EQ(result.points_filtered.height, 1U);
  EXPECT_EQ(result.points_filtered.data, expected_record);
}

TEST_F(PointCloudFrameAdapterTest, DownsamplingSwitchPreservesGeometryAndCompleteSourceRecords)
{
  auto clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer buffer(clock);
  buffer.setUsingDedicatedThread(true);
  setTransform(buffer, "base_link", "body_link");

  auto input = makeTwoPointOusterCloud();
  const auto header = input.header;
  pcl::PointCloud<robot_self_filter_ros::PointOuster> cloud;
  pcl::fromROSMsg(input, cloud);
  auto isolated = cloud.back();
  isolated.x = 3.0F;
  isolated.t = 303U;
  isolated.intensity = 33.0F;
  cloud.push_back(isolated);
  pcl::toROSMsg(cloud, input);
  input.header = header;
  sensor_msgs::msg::PointField extra;
  extra.name = "vendor_extra";
  extra.offset = input.point_step - 1U;
  extra.datatype = sensor_msgs::msg::PointField::UINT8;
  extra.count = 1U;
  input.fields.push_back(extra);
  input.data[2U * input.point_step - 1U] = 0xAB;
  input.data[3U * input.point_step - 1U] = 0xCD;
  const std::vector<std::uint8_t> expected_records(
    input.data.begin() + input.point_step, input.data.end());

  for (const bool enabled : {true, false}) {
    SCOPED_TRACE(enabled ? "Voxel enabled" : "Voxel disabled");
    robot_self_filter_pipeline::FilterConfig filter_config;
    robot_self_filter_ros::PointCloudFrameConfig frame_config;
    frame_config.filter_frame = "base_link";
    frame_config.downsampling_enabled = enabled;
    auto adapter = makeAdapter(
      robot_self_filter_ros::PointType::OUSTER, makeSphereModel(), filter_config,
      frame_config, buffer, clock->get_clock_type());

    const auto result = adapter->processMessage(input);

    ASSERT_EQ(result.outcome.disposition, robot_self_filter_ros::FrameDisposition::Filtered);
    EXPECT_EQ(result.stats.mask_inside, 1U);
    EXPECT_EQ(result.points_filtered.header, input.header);
    EXPECT_EQ(result.points_filtered.fields, input.fields);
    EXPECT_EQ(result.points_filtered.width, 2U);
    EXPECT_EQ(result.points_filtered.height, 1U);
    EXPECT_EQ(result.points_filtered.data, expected_records);
    if (enabled) {
      // Both surviving points are alone in their 5 cm cells (Min Points = 2).
      EXPECT_EQ(result.points_downsampled.width, 0U);
    } else {
      EXPECT_EQ(result.points_downsampled, result.points_filtered);
    }
  }
}

TEST_F(PointCloudFrameAdapterTest, MaskTfFailureReturnsNoOutput)
{
  auto clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer buffer(clock);
  buffer.setUsingDedicatedThread(true);
  robot_self_filter_pipeline::FilterConfig filter_config;
  robot_self_filter_ros::PointCloudFrameConfig frame_config;
  frame_config.downsampling_min_points = 1U;
  frame_config.filter_frame = "base_link";
  auto adapter = makeAdapter(
    robot_self_filter_ros::PointType::OUSTER, makeSphereModel(), filter_config,
    frame_config, buffer, clock->get_clock_type());
  const auto input = makeTwoPointOusterCloud();

  const auto result = adapter->processMessage(input);

  ASSERT_EQ(
    result.outcome.disposition,
    robot_self_filter_ros::FrameDisposition::FailOpen);
  EXPECT_EQ(
    result.outcome.failure_reason,
    robot_self_filter_ros::FrameFailureReason::RequiredStateUnavailable);
  EXPECT_TRUE(result.stats.passthrough);
  EXPECT_EQ(
    result.stats.fallback_reason,
    robot_self_filter_pipeline::MaskFallbackReason::IncompleteTransforms);
  EXPECT_TRUE(result.points_filtered.data.empty());
  EXPECT_TRUE(result.points_downsampled.data.empty());
}

TEST_F(PointCloudFrameAdapterTest, IntersectionSensorTfFailureReturnsNoOutput)
{
  auto clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer buffer(clock);
  buffer.setUsingDedicatedThread(true);
  setTransform(buffer, "base_link", "body_link");
  robot_self_filter_pipeline::FilterConfig filter_config;
  filter_config.mode = robot_self_filter_pipeline::FilterMode::Intersection;
  filter_config.intersection.sensor_frame = "missing_sensor";
  robot_self_filter_ros::PointCloudFrameConfig frame_config;
  frame_config.downsampling_min_points = 1U;
  frame_config.filter_frame = "base_link";
  auto adapter = makeAdapter(
    robot_self_filter_ros::PointType::OUSTER, makeSphereModel(), filter_config,
    frame_config, buffer, clock->get_clock_type());
  const auto input = makeTwoPointOusterCloud();

  const auto result = adapter->processMessage(input);

  ASSERT_EQ(
    result.outcome.disposition,
    robot_self_filter_ros::FrameDisposition::FailOpen);
  EXPECT_EQ(
    result.outcome.failure_reason,
    robot_self_filter_ros::FrameFailureReason::RequiredStateUnavailable);
  EXPECT_TRUE(result.stats.passthrough);
  EXPECT_EQ(
    result.stats.fallback_reason,
    robot_self_filter_pipeline::MaskFallbackReason::SensorTfLookupFailed);
  EXPECT_TRUE(result.points_filtered.data.empty());
  EXPECT_TRUE(result.points_downsampled.data.empty());
}

TEST_F(PointCloudFrameAdapterTest, OutputFrameTfFailureReturnsNoOutput)
{
  auto clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer buffer(clock);
  buffer.setUsingDedicatedThread(true);
  setTransform(buffer, "sensor", "body_link", 100.0);
  robot_self_filter_pipeline::FilterConfig filter_config;
  robot_self_filter_ros::PointCloudFrameConfig frame_config;
  frame_config.downsampling_min_points = 1U;
  frame_config.filter_frame = "base_link";
  auto adapter = makeAdapter(
    robot_self_filter_ros::PointType::OUSTER, makeSphereModel(), filter_config,
    frame_config, buffer, clock->get_clock_type());
  const auto input = makeTwoPointOusterCloud("sensor");

  const auto result = adapter->processMessage(input);

  ASSERT_EQ(
    result.outcome.disposition,
    robot_self_filter_ros::FrameDisposition::FailOpen);
  EXPECT_EQ(
    result.outcome.failure_reason,
    robot_self_filter_ros::FrameFailureReason::RequiredStateUnavailable);
  EXPECT_TRUE(result.stats.passthrough);
  EXPECT_EQ(
    result.stats.fallback_reason,
    robot_self_filter_pipeline::MaskFallbackReason::OutputFrameTfLookupFailed);
  EXPECT_TRUE(result.points_filtered.data.empty());
  EXPECT_TRUE(result.points_downsampled.data.empty());
}

TEST_F(PointCloudFrameAdapterTest, VoxelSelectionUsesFilterFrameButOutputPreservesSourceFrame)
{
  auto clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer buffer(clock);
  buffer.setUsingDedicatedThread(true);
  setTransform(buffer, "sensor", "body_link", 100.0);
  setTransform(buffer, "base_link", "sensor", 10.0);
  robot_self_filter_pipeline::FilterConfig filter_config;
  robot_self_filter_ros::PointCloudFrameConfig frame_config;
  frame_config.downsampling_min_points = 1U;
  frame_config.filter_frame = "base_link";
  auto adapter = makeAdapter(
    robot_self_filter_ros::PointType::XYZ, makeSphereModel(), filter_config,
    frame_config, buffer, clock->get_clock_type());
  const auto input = makeXyzCloud({pcl::PointXYZ(2.0F, 1.0F, 0.5F)}, "sensor");

  const auto result = adapter->processMessage(input);

  ASSERT_TRUE(result.outcome.hasOutput());
  EXPECT_FALSE(result.stats.passthrough);
  EXPECT_EQ(result.points_downsampled.header.frame_id, "sensor");
  pcl::PointCloud<pcl::PointXYZ> decoded;
  pcl::fromROSMsg(result.points_downsampled, decoded);
  ASSERT_EQ(decoded.size(), 1U);
  EXPECT_FLOAT_EQ(decoded.front().x, 2.0F);
  EXPECT_FLOAT_EQ(decoded.front().y, 1.0F);
  EXPECT_FLOAT_EQ(decoded.front().z, 0.5F);
}

TEST_F(PointCloudFrameAdapterTest, DownsamplingKeepsHeightAndRoiExtentsWithoutObstacleCleanup)
{
  auto clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer buffer(clock);
  buffer.setUsingDedicatedThread(true);
  setTransform(buffer, "base_link", "body_link");
  robot_self_filter_pipeline::FilterConfig filter_config;
  robot_self_filter_ros::PointCloudFrameConfig frame_config;
  frame_config.downsampling_min_points = 1U;
  frame_config.filter_frame = "base_link";
  auto adapter = makeAdapter(
    robot_self_filter_ros::PointType::OUSTER, makeSphereModel(), filter_config,
    frame_config, buffer, clock->get_clock_type());
  const auto input = makeCleanupOusterCloud();

  const auto result = adapter->processMessage(input);

  ASSERT_TRUE(result.outcome.hasOutput());
  EXPECT_EQ(result.points_filtered.header, input.header);
  EXPECT_EQ(result.points_filtered.fields, input.fields);
  EXPECT_EQ(result.points_filtered.point_step, input.point_step);
  EXPECT_EQ(result.points_filtered.width, 4U);
  EXPECT_EQ(result.points_filtered.data, input.data);
  EXPECT_EQ(result.points_downsampled.header.stamp, input.header.stamp);
  EXPECT_EQ(result.points_downsampled.header.frame_id, "base_link");
  EXPECT_EQ(result.stats.output_points, 4U);
  pcl::PointCloud<robot_self_filter_ros::PointOuster> decoded;
  pcl::fromROSMsg(result.points_downsampled, decoded);
  ASSERT_EQ(decoded.size(), 3U);
  EXPECT_FLOAT_EQ(decoded.front().x, 2.01F);
  EXPECT_FLOAT_EQ(decoded.front().z, 0.20F);
  EXPECT_FLOAT_EQ(decoded.front().intensity, 10.0F);
  EXPECT_EQ(decoded.front().t, 101U);
  EXPECT_EQ(decoded.front().reflectivity, 11U);
  EXPECT_EQ(decoded.front().ring, 12U);
  EXPECT_EQ(decoded.front().ambient, 13U);
  EXPECT_EQ(decoded.front().range, 14U);
}

TEST_F(PointCloudFrameAdapterTest, OrganizedZeroPolicyFlowsThroughRuntimeCloud)
{
  auto clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer buffer(clock);
  buffer.setUsingDedicatedThread(true);
  setTransform(buffer, "base_link", "body_link");
  robot_self_filter_pipeline::FilterConfig filter_config;
  filter_config.keep_organized = true;
  filter_config.removed_point_policy =
    robot_self_filter_pipeline::RemovedPointPolicy::Zero;
  robot_self_filter_ros::PointCloudFrameConfig frame_config;
  frame_config.downsampling_min_points = 1U;
  frame_config.filter_frame = "base_link";
  auto adapter = makeAdapter(
    robot_self_filter_ros::PointType::OUSTER, makeSphereModel(), filter_config,
    frame_config, buffer, clock->get_clock_type());

  const auto result = adapter->processMessage(makeTwoPointOusterCloud());

  ASSERT_TRUE(result.outcome.hasOutput());
  pcl::PointCloud<robot_self_filter_ros::PointOuster> navigation;
  pcl::fromROSMsg(result.points_downsampled, navigation);
  ASSERT_EQ(navigation.size(), 1U);
  EXPECT_FLOAT_EQ(navigation[0].x, 2.0F);
  EXPECT_EQ(result.points_filtered.width, 1U);
}

TEST_F(PointCloudFrameAdapterTest, OrganizedNanPolicyIsRemovedByFiniteCleanup)
{
  auto clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer buffer(clock);
  buffer.setUsingDedicatedThread(true);
  setTransform(buffer, "base_link", "body_link");
  robot_self_filter_pipeline::FilterConfig filter_config;
  filter_config.keep_organized = true;
  filter_config.removed_point_policy =
    robot_self_filter_pipeline::RemovedPointPolicy::NaN;
  robot_self_filter_ros::PointCloudFrameConfig frame_config;
  frame_config.downsampling_min_points = 1U;
  frame_config.filter_frame = "base_link";
  auto adapter = makeAdapter(
    robot_self_filter_ros::PointType::OUSTER, makeSphereModel(), filter_config,
    frame_config, buffer, clock->get_clock_type());

  const auto result = adapter->processMessage(makeTwoPointOusterCloud());

  ASSERT_TRUE(result.outcome.hasOutput());
  pcl::PointCloud<robot_self_filter_ros::PointOuster> navigation;
  pcl::fromROSMsg(result.points_downsampled, navigation);
  ASSERT_EQ(navigation.size(), 1U);
  EXPECT_FLOAT_EQ(navigation.front().x, 2.0F);
}

TEST_F(PointCloudFrameAdapterTest, FullOutputCopiesOrganizedRecordsWithoutRowPadding)
{
  auto clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer buffer(clock);
  buffer.setUsingDedicatedThread(true);
  setTransform(buffer, "base_link", "body_link");
  robot_self_filter_pipeline::FilterConfig filter_config;
  robot_self_filter_ros::PointCloudFrameConfig frame_config;
  frame_config.downsampling_min_points = 1U;
  frame_config.filter_frame = "base_link";
  auto adapter = makeAdapter(
    robot_self_filter_ros::PointType::XYZ, makeSphereModel(), filter_config,
    frame_config, buffer, clock->get_clock_type());

  const auto packed = makeXyzCloud(
    {
      pcl::PointXYZ(0.0F, 0.0F, 0.0F),
      pcl::PointXYZ(2.0F, 0.0F, 0.0F),
      pcl::PointXYZ(3.0F, 0.0F, 0.0F),
      pcl::PointXYZ(0.5F, 0.0F, 0.0F)});
  const std::size_t point_step = packed.point_step;
  const std::size_t packed_row_step = 2U * point_step;
  const std::size_t padded_row_step = packed_row_step + 2U;
  auto input = packed;
  input.width = 2U;
  input.height = 2U;
  input.row_step = static_cast<std::uint32_t>(padded_row_step);
  input.data.assign(2U * padded_row_step, 0xEEU);
  std::copy_n(packed.data.begin(), packed_row_step, input.data.begin());
  std::copy_n(
    packed.data.begin() + static_cast<std::ptrdiff_t>(packed_row_step),
    packed_row_step,
    input.data.begin() + static_cast<std::ptrdiff_t>(padded_row_step));
  std::vector<std::uint8_t> expected;
  expected.insert(
    expected.end(),
    input.data.begin() + static_cast<std::ptrdiff_t>(point_step),
    input.data.begin() + static_cast<std::ptrdiff_t>(2U * point_step));
  expected.insert(
    expected.end(),
    input.data.begin() + static_cast<std::ptrdiff_t>(padded_row_step),
    input.data.begin() + static_cast<std::ptrdiff_t>(padded_row_step + point_step));

  const auto result = adapter->processMessage(input);

  ASSERT_TRUE(result.outcome.hasOutput());
  EXPECT_EQ(result.points_filtered.header, input.header);
  EXPECT_EQ(result.points_filtered.fields, input.fields);
  EXPECT_EQ(result.points_filtered.width, 2U);
  EXPECT_EQ(result.points_filtered.height, 1U);
  EXPECT_EQ(result.points_filtered.row_step, 2U * input.point_step);
  EXPECT_EQ(result.points_filtered.data, expected);
}

}  // namespace

TEST_F(PointCloudFrameAdapterTest, MinimumCountSelectsFirstCompleteRecordAndLeavesFullCloudIntact)
{
  auto clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer buffer(clock);
  buffer.setUsingDedicatedThread(true);
  setTransform(buffer, "base_link", "body_link");
  robot_self_filter_pipeline::FilterConfig filter_config;
  robot_self_filter_ros::PointCloudFrameConfig config;
  config.filter_frame = "base_link";
  config.downsampling_min_points = 2U;
  auto adapter = makeAdapter(robot_self_filter_ros::PointType::OUSTER, makeSphereModel(),
    filter_config, config, buffer, clock->get_clock_type());
  auto input = makeCleanupOusterCloud();
  sensor_msgs::msg::PointField extra;
  extra.name = "vendor_extra";
  extra.offset = input.point_step - 1U;
  extra.datatype = sensor_msgs::msg::PointField::UINT8;
  extra.count = 1U;
  input.fields.push_back(extra);
  input.data[input.point_step - 1U] = 0xAB;
  const auto result = adapter->processMessage(input);
  ASSERT_TRUE(result.outcome.hasOutput());
  EXPECT_EQ(result.points_filtered.data, input.data);
  EXPECT_EQ(result.points_filtered.fields, input.fields);
  EXPECT_EQ(result.points_downsampled.header, input.header);
  EXPECT_EQ(result.points_downsampled.fields, input.fields);
  EXPECT_EQ(result.points_downsampled.width, 1U);
  EXPECT_EQ(result.points_downsampled.data,
    (std::vector<std::uint8_t>(input.data.begin(), input.data.begin() + input.point_step)));
}

TEST_F(PointCloudFrameAdapterTest, VoxelGridIsAnchoredInFilterFrameWithoutChangingSourceRecords)
{
  auto clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer buffer(clock);
  buffer.setUsingDedicatedThread(true);
  setTransform(buffer, "base_link", "body_link");
  setTransform(buffer, "base_link", "sensor", 0.035);
  robot_self_filter_pipeline::FilterConfig filter_config;
  robot_self_filter_ros::PointCloudFrameConfig config;
  config.filter_frame = "base_link";
  config.downsampling_min_points = 2U;
  auto adapter = makeAdapter(robot_self_filter_ros::PointType::XYZ, makeSphereModel(),
    filter_config, config, buffer, clock->get_clock_type());
  const auto input = makeXyzCloud(
    {pcl::PointXYZ(2.01F, 0.0F, 0.2F), pcl::PointXYZ(2.02F, 0.0F, 0.2F)}, "sensor");
  const auto result = adapter->processMessage(input);
  ASSERT_TRUE(result.outcome.hasOutput());
  EXPECT_EQ(result.points_filtered.data, input.data);
  EXPECT_EQ(result.points_filtered.header, input.header);
  // The two source-frame neighbors fall on opposite filter-frame voxel sides.
  EXPECT_EQ(result.points_downsampled.width, 0U);
}
