// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <tf2/LinearMath/Transform.h>

#include "hsky_self_filtering_core/geometry/shape.h"
#include "hsky_self_filtering_core/geometry/body_factory.h"
#include "hsky_self_filtering_core/model/collision_body.h"
#include "hsky_self_filtering_core/algorithms/filter_config.h"
#include "hsky_self_filtering_core/algorithms/filter_execution_stats.h"
#include "hsky_self_filtering_core/pipeline/self_filter_frame_pipeline.h"
#include "hsky_self_filtering_core/algorithms/frame_info.h"
#include "hsky_self_filtering_core/algorithms/transform_provider.h"

namespace
{

class MapTransformProvider : public robot_self_filter_pipeline::TransformProvider
{
public:
  void set(
    const std::string & target,
    const std::string & source,
    const tf2::Transform & transform)
  {
    transforms_[std::make_pair(target, source)] = transform;
  }

  mutable std::vector<robot_self_filter_pipeline::TimeStamp> lookup_stamps;

  bool lookupTransform(
    const std::string & target,
    const std::string & source,
    const robot_self_filter_pipeline::TimeStamp & stamp,
    tf2::Transform & output) const override
  {
    lookup_stamps.push_back(stamp);
    if (target == source) {
      output = tf2::Transform::getIdentity();
      return true;
    }
    const auto found = transforms_.find(std::make_pair(target, source));
    if (found == transforms_.end()) {
      return false;
    }
    output = found->second;
    return true;
  }

private:
  std::map<std::pair<std::string, std::string>, tf2::Transform> transforms_;
};

tf2::Transform translation(const double x, const double y = 0.0, const double z = 0.0)
{
  tf2::Transform transform = tf2::Transform::getIdentity();
  transform.setOrigin(tf2::Vector3(x, y, z));
  return transform;
}

robot_self_filter_model::CollisionBodies makeSphereModel()
{
  robot_self_filter_geometry::Sphere shape(1.0);
  robot_self_filter_geometry::GeometryExpansion expansion;
  expansion.generic_scale = 1.0;
  expansion.generic_padding = 0.0;

  robot_self_filter_model::CollisionBody collision_body;
  collision_body.parent_frame = "body_link";
  collision_body.body = robot_self_filter_geometry::createExpandedBodyFromShape(
    shape, expansion);

  robot_self_filter_model::CollisionBodies collision_bodies;
  collision_bodies.push_back(std::move(collision_body));
  return collision_bodies;
}

robot_self_filter_pipeline::FrameHeader frameHeader(const std::string & frame)
{
  robot_self_filter_pipeline::FrameHeader header;
  header.frame_id = frame;
  header.time_stamp.sec = 42;
  header.time_stamp.nanosec = 17U;
  return header;
}

template<typename PointT>
robot_self_filter_pipeline::SelfFilterFrameInput<PointT> makeInput(
  const std::string & frame,
  std::initializer_list<PointT> points)
{
  robot_self_filter_pipeline::SelfFilterFrameInput<PointT> input;
  input.frame_header = frameHeader(frame);
  input.cloud.header.frame_id = frame;
  input.cloud.points.assign(points.begin(), points.end());
  input.cloud.width = static_cast<std::uint32_t>(input.cloud.points.size());
  input.cloud.height = 1U;
  input.cloud.is_dense = true;
  return input;
}

TEST(SelfFilterFramePipeline, TransformsBeforeMaskAndPreservesTypedFields)
{
  MapTransformProvider transforms;
  transforms.set("filter", "sensor", translation(10.0));
  transforms.set("filter", "body_link", translation(10.0));
  robot_self_filter_pipeline::FilterConfig filter_config;
  robot_self_filter_pipeline::SelfFilterFramePipeline<pcl::PointXYZI> frame_pipeline(
    makeSphereModel(), filter_config, "filter", transforms);

  pcl::PointXYZI inside;
  inside.x = 0.0F;
  inside.intensity = 11.0F;
  pcl::PointXYZI outside;
  outside.x = 2.0F;
  outside.intensity = 22.0F;
  const auto input = makeInput<pcl::PointXYZI>(
    "sensor", {inside, outside});

  const auto result = frame_pipeline.processFrame(input);

  EXPECT_EQ(result.status, robot_self_filter_pipeline::SelfFilterFrameStatus::Filtered);
  EXPECT_EQ(result.error, robot_self_filter_pipeline::SelfFilterFrameError::None);
  EXPECT_EQ(result.cloud_header.frame_id, "filter");
  EXPECT_EQ(result.filtered_cloud.header.frame_id, "filter");
  EXPECT_EQ(result.keep_mask, (std::vector<std::uint8_t>{0U, 1U}));
  ASSERT_EQ(result.filtered_cloud.size(), 1U);
  EXPECT_FLOAT_EQ(result.filtered_cloud.front().x, 12.0F);
  EXPECT_FLOAT_EQ(result.filtered_cloud.front().intensity, 22.0F);
  EXPECT_EQ(result.stats.input_points, 2U);
  EXPECT_EQ(result.stats.output_points, 1U);
  ASSERT_EQ(result.pose_views.size(), 1U);
  EXPECT_TRUE(result.pose_views.front().active);
  EXPECT_DOUBLE_EQ(result.pose_views.front().pose.getOrigin().x(), 10.0);

  EXPECT_FLOAT_EQ(input.cloud.points[0].x, 0.0F);
  EXPECT_FLOAT_EQ(input.cloud.points[1].x, 2.0F);
}

TEST(SelfFilterFramePipeline, MissingCanonicalTransformRequestsUntouchedPassthrough)
{
  MapTransformProvider transforms;
  transforms.set("filter", "body_link", tf2::Transform::getIdentity());
  robot_self_filter_pipeline::FilterConfig filter_config;
  robot_self_filter_pipeline::SelfFilterFramePipeline<pcl::PointXYZ> frame_pipeline(
    makeSphereModel(), filter_config, "filter", transforms);
  const auto input = makeInput<pcl::PointXYZ>(
    "sensor", {pcl::PointXYZ(2.0F, 0.0F, 0.0F)});

  const auto result = frame_pipeline.processFrame(input);

  EXPECT_EQ(result.status, robot_self_filter_pipeline::SelfFilterFrameStatus::Passthrough);
  EXPECT_EQ(
    result.error,
    robot_self_filter_pipeline::SelfFilterFrameError::CanonicalFrameTransformUnavailable);
  EXPECT_EQ(result.cloud_header.frame_id, "sensor");
  EXPECT_EQ(result.filtered_cloud.header.frame_id, "sensor");
  ASSERT_EQ(result.filtered_cloud.size(), 1U);
  EXPECT_FLOAT_EQ(result.filtered_cloud.front().x, 2.0F);
  EXPECT_EQ(result.keep_mask, (std::vector<std::uint8_t>{1U}));
  EXPECT_TRUE(result.stats.passthrough);
  EXPECT_EQ(result.stats.configured_units, 1U);
  EXPECT_EQ(result.stats.input_points, 1U);
  EXPECT_EQ(result.stats.output_points, 1U);
  EXPECT_EQ(
    result.stats.fallback_reason,
    robot_self_filter_pipeline::MaskFallbackReason::OutputFrameTfLookupFailed);
}

TEST(SelfFilterFramePipeline, MissingBodyTransformRequestsMaskPassthrough)
{
  MapTransformProvider transforms;
  transforms.set("filter", "sensor", translation(5.0));
  robot_self_filter_pipeline::FilterConfig filter_config;
  robot_self_filter_pipeline::SelfFilterFramePipeline<pcl::PointXYZ> frame_pipeline(
    makeSphereModel(), filter_config, "filter", transforms);
  const auto input = makeInput<pcl::PointXYZ>(
    "sensor", {pcl::PointXYZ(2.0F, 0.0F, 0.0F)});

  const auto result = frame_pipeline.processFrame(input);

  EXPECT_EQ(result.status, robot_self_filter_pipeline::SelfFilterFrameStatus::Passthrough);
  EXPECT_EQ(result.error, robot_self_filter_pipeline::SelfFilterFrameError::MaskFallback);
  EXPECT_EQ(result.cloud_header.frame_id, "filter");
  EXPECT_EQ(result.filtered_cloud.header.frame_id, "filter");
  ASSERT_EQ(result.filtered_cloud.size(), 1U);
  EXPECT_FLOAT_EQ(result.filtered_cloud.front().x, 7.0F);
  EXPECT_EQ(result.keep_mask, (std::vector<std::uint8_t>{1U}));
  EXPECT_TRUE(result.stats.passthrough);
  EXPECT_EQ(
    result.stats.fallback_reason,
    robot_self_filter_pipeline::MaskFallbackReason::IncompleteTransforms);
  ASSERT_EQ(result.pose_views.size(), 1U);
  EXPECT_FALSE(result.pose_views.front().active);
}

TEST(SelfFilterFramePipeline, GeometryMaskKeepsIsolatedPointsOutsideTheRobot)
{
  MapTransformProvider transforms;
  transforms.set("filter", "body_link", tf2::Transform::getIdentity());
  robot_self_filter_pipeline::FilterConfig filter_config;
  robot_self_filter_pipeline::SelfFilterFramePipeline<pcl::PointXYZ> frame_pipeline(
    makeSphereModel(), filter_config, "filter", transforms);
  const auto input = makeInput<pcl::PointXYZ>(
    "filter",
    {
      pcl::PointXYZ(0.0F, 0.0F, 0.0F),
      pcl::PointXYZ(2.0F, 0.0F, 0.0F),
      pcl::PointXYZ(2.05F, 0.0F, 0.0F),
      pcl::PointXYZ(6.0F, 0.0F, 0.0F),
    });

  const auto result = frame_pipeline.processFrame(input);

  ASSERT_TRUE(result.filtered());
  EXPECT_EQ(
    result.keep_mask,
    (std::vector<std::uint8_t>{0U, 1U, 1U, 1U}));
  ASSERT_EQ(result.filtered_cloud.size(), 3U);
  EXPECT_FLOAT_EQ(result.filtered_cloud.back().x, 6.0F);
  EXPECT_EQ(result.stats.removed_points, 1U);
}

TEST(SelfFilterFramePipeline, CompactGeometryOutputPreservesNonFinitePointsAndMaskContract)
{
  MapTransformProvider transforms;
  transforms.set("filter", "body_link", tf2::Transform::getIdentity());
  robot_self_filter_pipeline::FilterConfig filter_config;
  robot_self_filter_pipeline::SelfFilterFramePipeline<pcl::PointXYZ> frame_pipeline(
    makeSphereModel(), filter_config, "filter", transforms);
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float infinity = std::numeric_limits<float>::infinity();
  const auto input = makeInput<pcl::PointXYZ>(
    "filter",
    {
      pcl::PointXYZ(0.0F, 0.0F, 0.0F),
      pcl::PointXYZ(2.0F, 0.0F, 0.0F),
      pcl::PointXYZ(nan, 0.0F, 0.0F),
      pcl::PointXYZ(2.05F, 0.0F, 0.0F),
      pcl::PointXYZ(infinity, 0.0F, 0.0F),
      pcl::PointXYZ(6.0F, 0.0F, 0.0F),
    });

  const auto result = frame_pipeline.processFrame(input);

  ASSERT_TRUE(result.filtered()) << result.message;
  EXPECT_EQ(result.error, robot_self_filter_pipeline::SelfFilterFrameError::None);
  EXPECT_EQ(
    result.keep_mask,
    (std::vector<std::uint8_t>{0U, 1U, 1U, 1U, 1U, 1U}));
  ASSERT_EQ(result.filtered_cloud.size(), 5U);
  EXPECT_FLOAT_EQ(result.filtered_cloud[0].x, 2.0F);
  EXPECT_TRUE(std::isnan(result.filtered_cloud[1].x));
  EXPECT_FLOAT_EQ(result.filtered_cloud[2].x, 2.05F);
  EXPECT_TRUE(std::isinf(result.filtered_cloud[3].x));
  EXPECT_FLOAT_EQ(result.filtered_cloud[4].x, 6.0F);
  EXPECT_EQ(result.stats.output_points, 5U);
  EXPECT_EQ(result.stats.kept_points, 5U);
  EXPECT_EQ(result.stats.removed_points, 1U);
}

TEST(SelfFilterFramePipeline, OrganizedZeroSlotsAreCreatedAfterTheCanonicalTransform)
{
  MapTransformProvider transforms;
  transforms.set("filter", "sensor", translation(5.0));
  transforms.set("filter", "body_link", translation(5.0));
  robot_self_filter_pipeline::FilterConfig filter_config;
  filter_config.keep_organized = true;
  filter_config.removed_point_policy = robot_self_filter_pipeline::RemovedPointPolicy::Zero;
  robot_self_filter_pipeline::SelfFilterFramePipeline<pcl::PointXYZ> frame_pipeline(
    makeSphereModel(), filter_config, "filter", transforms);
  const auto input = makeInput<pcl::PointXYZ>(
    "sensor",
    {
      pcl::PointXYZ(0.0F, 0.0F, 0.0F),
      pcl::PointXYZ(2.0F, 0.0F, 0.0F),
    });

  const auto result = frame_pipeline.processFrame(input);

  ASSERT_TRUE(result.filtered());
  ASSERT_EQ(result.filtered_cloud.size(), 2U);
  EXPECT_FLOAT_EQ(result.filtered_cloud[0].x, 0.0F);
  EXPECT_FLOAT_EQ(result.filtered_cloud[1].x, 7.0F);
}

TEST(SelfFilterFramePipeline, OrganizedNanSlotsRemainInFilterOutput)
{
  MapTransformProvider transforms;
  transforms.set("filter", "sensor", translation(5.0));
  transforms.set("filter", "body_link", translation(5.0));
  robot_self_filter_pipeline::FilterConfig filter_config;
  filter_config.keep_organized = true;
  filter_config.removed_point_policy = robot_self_filter_pipeline::RemovedPointPolicy::NaN;
  robot_self_filter_pipeline::SelfFilterFramePipeline<pcl::PointXYZ> frame_pipeline(
    makeSphereModel(), filter_config, "filter", transforms);
  const auto input = makeInput<pcl::PointXYZ>(
    "sensor",
    {
      pcl::PointXYZ(0.0F, 0.0F, 0.0F),
      pcl::PointXYZ(2.0F, 0.0F, 0.0F),
    });

  const auto result = frame_pipeline.processFrame(input);

  ASSERT_TRUE(result.filtered());
  ASSERT_EQ(result.filtered_cloud.size(), 2U);
  EXPECT_TRUE(std::isnan(result.filtered_cloud[0].x));
  EXPECT_FLOAT_EQ(result.filtered_cloud[1].x, 7.0F);
}

// The first front face is at x = 0.75, the second at x = 1.25 in the wrist frame.
std::unique_ptr<robot_self_filter_model::VisualRayModel> makeWristVisualModel(
  const std::string & visuals = R"(
    <visual><origin xyz="0.8 0 0"/><geometry><box size="0.1 0.2 0.2"/></geometry></visual>
    <visual><origin xyz="1.3 0 0"/><geometry><box size="0.1 0.2 0.2"/></geometry></visual>)")
{
  robot_self_filter_model::UrdfModelSource source;
  source.robot_description = R"(<robot name="wrist_fixture"><link name="wrist">)" + visuals + R"(
    <collision><geometry><sphere radius="0.01"/></geometry></collision></link></robot>)";
  source.include_links = {"wrist"};
  return robot_self_filter_model::buildVisualRayModel(source);
}

TEST(SelfFilterFramePipeline, VisualRangeMatchesFirstVisibleSurfaceFromTheStampedLidarOrigin)
{
  MapTransformProvider transforms;
  transforms.set("filter", "os_lidar", translation(3.0, 2.0));
  transforms.set("filter", "wrist", translation(3.0, 2.0));
  transforms.set("filter", "body_link", translation(12.0, 2.0));
  robot_self_filter_pipeline::FilterConfig config;
  config.visual_range_tolerance = 0.040;
  config.visual_min_range = 0.30;
  robot_self_filter_pipeline::SelfFilterFramePipeline<pcl::PointXYZI> pipeline(
    makeSphereModel(), config, "filter", transforms, makeWristVisualModel());

  auto input = makeInput<pcl::PointXYZI>("os_lidar", {});
  for (float x : {0.70F, 0.72F, 0.75F, 0.78F, 0.80F, 1.25F, 8.0F, 9.0F}) {
    pcl::PointXYZI point;
    point.x = x;
    point.intensity = 100.0F + x;
    input.cloud.push_back(point);
  }

  const auto result = pipeline.processFrame(input);

  ASSERT_TRUE(result.filtered()) << result.message;
  EXPECT_EQ(result.keep_mask, (std::vector<std::uint8_t>{1, 0, 0, 0, 1, 1, 1, 0}));
  EXPECT_EQ(result.stats.mask_visual_surface, 3U);
  EXPECT_EQ(result.stats.mask_inside, 1U);
  ASSERT_EQ(result.filtered_cloud.size(), 4U);
  EXPECT_FLOAT_EQ(result.filtered_cloud[2].intensity, 101.25F);
  ASSERT_FALSE(transforms.lookup_stamps.empty());
  for (const auto & stamp : transforms.lookup_stamps) {
    EXPECT_EQ(stamp.sec, input.frame_header.time_stamp.sec);
    EXPECT_EQ(stamp.nanosec, input.frame_header.time_stamp.nanosec);
  }

  // The arm has moved by the next cloud. Only its new first visible surface matches.
  transforms.set("filter", "wrist", translation(3.5, 2.0));
  input.frame_header.time_stamp.sec++;
  const auto moved = pipeline.processFrame(input);
  ASSERT_TRUE(moved.filtered()) << moved.message;
  EXPECT_EQ(moved.keep_mask, (std::vector<std::uint8_t>{1, 1, 1, 1, 1, 0, 1, 0}));
}

TEST(SelfFilterFramePipeline, VisualRangeRespectsSensorMinimumAndOrganizedInvertedMask)
{
  MapTransformProvider transforms;
  transforms.set("filter", "wrist", translation(-0.6));
  transforms.set("filter", "body_link", translation(12.0));
  robot_self_filter_pipeline::FilterConfig config;
  config.visual_range_tolerance = 0.040;
  config.visual_min_range = 0.30;
  config.keep_organized = true;
  config.invert = true;
  robot_self_filter_pipeline::SelfFilterFramePipeline<pcl::PointXYZ> pipeline(
    makeSphereModel(), config, "filter", transforms, makeWristVisualModel());
  const auto input = makeInput<pcl::PointXYZ>(
    "filter", {pcl::PointXYZ(0.15F, 0.0F, 0.0F), pcl::PointXYZ(0.65F, 0.0F, 0.0F),
      pcl::PointXYZ(0.65F, 1.0F, 0.0F)});

  const auto result = pipeline.processFrame(input);
  ASSERT_TRUE(result.filtered()) << result.message;
  // The 0.15 m box is entirely below the sensor minimum. Inversion retains the 0.65 m self hit.
  EXPECT_EQ(result.keep_mask, (std::vector<std::uint8_t>{0, 1, 0}));
  EXPECT_FLOAT_EQ(result.filtered_cloud[1].x, 0.65F);
  EXPECT_EQ(result.filtered_cloud.size(), input.cloud.size());
  EXPECT_TRUE(std::isnan(result.filtered_cloud.front().x));
  EXPECT_TRUE(std::isnan(result.filtered_cloud.back().x));
}

TEST(SelfFilterFramePipeline, NearClipAppliesToTheHitAndAllowsForRangeNoiseOnTheMeasuredPoint)
{
  MapTransformProvider transforms;
  transforms.set("filter", "wrist", translation(-0.445));  // Front visual surface at 0.305 m.
  transforms.set("filter", "body_link", translation(12.0));
  robot_self_filter_pipeline::FilterConfig config;
  config.visual_range_tolerance = 0.010;
  config.visual_min_range = 0.30;
  robot_self_filter_pipeline::SelfFilterFramePipeline<pcl::PointXYZ> pipeline(
    makeSphereModel(), config, "filter", transforms, makeWristVisualModel());

  const float rounded_down = std::nextafter(0.30F, 0.0F);
  ASSERT_LT(rounded_down, config.visual_min_range);
  const auto input = makeInput<pcl::PointXYZ>(
    "filter", {pcl::PointXYZ(rounded_down, 0.0F, 0.0F), pcl::PointXYZ(0.285F, 0.0F, 0.0F)});
  EXPECT_EQ(pipeline.processFrame(input).keep_mask, (std::vector<std::uint8_t>{0, 1}));
}

TEST(SelfFilterFramePipeline, SamplesGpuLidarTexelInTheRotatedSensorFrame)
{
  MapTransformProvider transforms;
  tf2::Transform filter_T_sensor = translation(3.0, 2.0, 1.0);
  tf2::Quaternion rotation;
  rotation.setRPY(0.0, 0.0, std::acos(-1.0) * 0.5);
  filter_T_sensor.setRotation(rotation);
  transforms.set("filter", "os_lidar", filter_T_sensor);
  transforms.set("filter", "wrist", filter_T_sensor * translation(0.0, 0.1875, 0.1875));
  transforms.set("filter", "body_link", translation(12.0));
  robot_self_filter_pipeline::FilterConfig config;
  config.visual_range_tolerance = 0.010;
  config.visual_min_range = 0.30;
  const float range = 0.75F * std::sqrt(1.125F);
  const auto input = makeInput<pcl::PointXYZ>(
    "os_lidar", {pcl::PointXYZ(range, 0.0F, 0.0F), pcl::PointXYZ(range + 0.1F, 0.0F, 0.0F)});

  robot_self_filter_pipeline::SelfFilterFramePipeline<pcl::PointXYZ> exact(
    makeSphereModel(), config, "filter", transforms, makeWristVisualModel());
  EXPECT_EQ(exact.processFrame(input).keep_mask, (std::vector<std::uint8_t>{1, 1}));

  // A +X sample falls in the centre-right texel on a 4x4 face, direction (1, 0.25, 0.25).
  config.visual_cubemap_face_pixels = 4;
  robot_self_filter_pipeline::SelfFilterFramePipeline<pcl::PointXYZ> simulated(
    makeSphereModel(), config, "filter", transforms, makeWristVisualModel());
  EXPECT_EQ(simulated.processFrame(input).keep_mask, (std::vector<std::uint8_t>{0, 1}));
}

TEST(SelfFilterFramePipeline, GpuSilhouetteGuardChecksDepthAndHonorsClearOcclusion)
{
  // The measured ray points along +X. The 256x256 texel centre has y/x = z/x = 1/256.
  // Its ray misses the wrist box by 60 micrometres; +1/32 texel intersects its front face.
  const std::string wrist = R"(<visual><origin xyz="0.7505 0.012990 0"/>
    <geometry><box size="0.001 0.020 0.02"/></geometry></visual>)";
  MapTransformProvider transforms;
  transforms.set("filter", "body_link", translation(12.0));
  transforms.set("filter", "wrist", translation(0.0));
  robot_self_filter_pipeline::FilterConfig config;
  config.visual_range_tolerance = 0.01;
  config.visual_min_range = 0.30;
  config.visual_cubemap_face_pixels = 256;
  robot_self_filter_pipeline::SelfFilterFramePipeline<pcl::PointXYZ> pipeline(
    makeSphereModel(), config, "filter", transforms, makeWristVisualModel(wrist));
  const auto input = makeInput<pcl::PointXYZ>(
    "filter", {pcl::PointXYZ(0.70F, 0, 0), pcl::PointXYZ(0.75F, 0, 0),
      pcl::PointXYZ(0.80F, 0, 0)});
  const auto edge = pipeline.processFrame(input);
  EXPECT_EQ(edge.keep_mask, (std::vector<std::uint8_t>{1, 0, 1}));
  EXPECT_EQ(edge.stats.mask_visual_surface, 1U);

  transforms.set("filter", "wrist", translation(0.0, 0.0003));
  EXPECT_EQ(pipeline.processFrame(input).keep_mask, (std::vector<std::uint8_t>{1, 1, 1}));

  // This thin closer box affects only the centre ray. Its depth rules out the far wrist.
  transforms.set("filter", "wrist", translation(0.0));
  const std::string blocker = R"(<visual><origin xyz="0.5005 0.001953 0"/>
    <geometry><box size="0.001 0.00004 0.02"/></geometry></visual>)";
  robot_self_filter_pipeline::SelfFilterFramePipeline<pcl::PointXYZ> occluded(
    makeSphereModel(), config, "filter", transforms, makeWristVisualModel(wrist + blocker));
  EXPECT_EQ(occluded.processFrame(input).keep_mask, (std::vector<std::uint8_t>{1, 1, 1}));
}

TEST(SelfFilterFramePipeline, MissingVisualTransformWithholdsFrameOnlyWhenEnabled)
{
  MapTransformProvider transforms;
  transforms.set("filter", "body_link", translation(12.0));
  robot_self_filter_pipeline::FilterConfig config;
  config.visual_range_tolerance = 0.040;
  robot_self_filter_pipeline::SelfFilterFramePipeline<pcl::PointXYZ> pipeline(
    makeSphereModel(), config, "filter", transforms, makeWristVisualModel());
  const auto input = makeInput<pcl::PointXYZ>("filter", {pcl::PointXYZ(0.75F, 0.0F, 0.0F)});
  const auto result = pipeline.processFrame(input);
  ASSERT_TRUE(result.passthrough());
  EXPECT_EQ(result.stats.fallback_reason,
    robot_self_filter_pipeline::MaskFallbackReason::IncompleteTransforms);

  config.visual_range_tolerance = 0.0;
  robot_self_filter_pipeline::SelfFilterFramePipeline<pcl::PointXYZ> disabled(
    makeSphereModel(), config, "filter", transforms, makeWristVisualModel());
  const auto without_visual = disabled.processFrame(input);
  ASSERT_TRUE(without_visual.filtered());
  EXPECT_EQ(without_visual.keep_mask, (std::vector<std::uint8_t>{1}));
}

TEST(SelfFilterFramePipeline, RejectsAnEmptyInputFrame)
{
  MapTransformProvider transforms;
  transforms.set("filter", "body_link", tf2::Transform::getIdentity());
  robot_self_filter_pipeline::FilterConfig filter_config;
  robot_self_filter_pipeline::SelfFilterFramePipeline<pcl::PointXYZ> frame_pipeline(
    makeSphereModel(), filter_config, "filter", transforms);
  const auto input = makeInput<pcl::PointXYZ>(
    "", {pcl::PointXYZ(2.0F, 0.0F, 0.0F)});

  const auto result = frame_pipeline.processFrame(input);

  EXPECT_EQ(result.status, robot_self_filter_pipeline::SelfFilterFrameStatus::Error);
  EXPECT_EQ(result.error, robot_self_filter_pipeline::SelfFilterFrameError::InvalidInput);
  EXPECT_FALSE(result.filtered());
  EXPECT_FALSE(result.passthrough());
}

}  // namespace
