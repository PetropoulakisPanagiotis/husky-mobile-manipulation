#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>

#include "hsky_self_filtering_core/algorithms/mask_filter.h"
#include "hsky_self_filtering_core/geometry/body.h"
#include "hsky_self_filtering_core/geometry/body_factory.h"
#include "hsky_self_filtering_core/geometry/shape.h"
#include "hsky_self_filtering_core/model/collision_body.h"

namespace
{

TEST(PipelineEnumNames, ReturnCanonicalNamesAndUnknownForInvalidValues)
{
  using robot_self_filter_pipeline::FilterMode;
  using robot_self_filter_pipeline::MaskFallbackReason;
  using robot_self_filter_pipeline::RemovedPointPolicy;

  EXPECT_STREQ(
    robot_self_filter_pipeline::filterModeName(FilterMode::Containment), "containment");
  EXPECT_STREQ(
    robot_self_filter_pipeline::filterModeName(FilterMode::Intersection), "intersection");
  EXPECT_STREQ(robot_self_filter_pipeline::filterModeName(static_cast<FilterMode>(-1)), "unknown");

  EXPECT_STREQ(
    robot_self_filter_pipeline::removedPointPolicyName(RemovedPointPolicy::NaN), "nan");
  EXPECT_STREQ(
    robot_self_filter_pipeline::removedPointPolicyName(RemovedPointPolicy::Zero), "zero");
  EXPECT_STREQ(
    robot_self_filter_pipeline::removedPointPolicyName(static_cast<RemovedPointPolicy>(-1)),
    "unknown");

  EXPECT_STREQ(
    robot_self_filter_pipeline::maskFallbackReasonName(MaskFallbackReason::None), "none");
  EXPECT_STREQ(
    robot_self_filter_pipeline::maskFallbackReasonName(MaskFallbackReason::NoCheckUnits),
    "no_check_units");
  EXPECT_STREQ(
    robot_self_filter_pipeline::maskFallbackReasonName(MaskFallbackReason::NoActiveUnits),
    "no_active_units");
  EXPECT_STREQ(
    robot_self_filter_pipeline::maskFallbackReasonName(MaskFallbackReason::SensorOriginNone),
    "sensor_origin_none");
  EXPECT_STREQ(
    robot_self_filter_pipeline::maskFallbackReasonName(MaskFallbackReason::SensorFrameEmpty),
    "sensor_frame_empty");
  EXPECT_STREQ(
    robot_self_filter_pipeline::maskFallbackReasonName(MaskFallbackReason::SensorTfLookupFailed),
    "sensor_tf_lookup_failed");
  EXPECT_STREQ(
    robot_self_filter_pipeline::maskFallbackReasonName(MaskFallbackReason::IncompleteTransforms),
    "incomplete_transforms");
  EXPECT_STREQ(
    robot_self_filter_pipeline::maskFallbackReasonName(
      MaskFallbackReason::OutputFrameTfLookupFailed),
    "output_frame_tf_lookup_failed");
  EXPECT_STREQ(
    robot_self_filter_pipeline::maskFallbackReasonName(static_cast<MaskFallbackReason>(255)),
    "unknown");
}

static_assert(
  !std::is_copy_constructible<robot_self_filter_model::CollisionBody>::value,
  "CollisionBody must remain move-only");
static_assert(
  !std::is_copy_assignable<robot_self_filter_model::CollisionBody>::value,
  "CollisionBody must remain move-only");
static_assert(
  std::is_move_constructible<robot_self_filter_model::CollisionBody>::value,
  "CollisionBody must remain movable");
static_assert(
  std::is_move_assignable<robot_self_filter_model::CollisionBody>::value,
  "CollisionBody must remain move-assignable");

class StaticTransformProvider : public robot_self_filter_pipeline::TransformProvider
{
public:
  explicit StaticTransformProvider(
    tf2::Transform sensor_tf = tf2::Transform::getIdentity(),
    bool sensor_lookup_ok = true,
    bool body_lookup_ok = true,
    tf2::Transform body_tf = tf2::Transform::getIdentity())
  : sensor_tf_(std::move(sensor_tf)),
    sensor_lookup_ok_(sensor_lookup_ok),
    body_lookup_ok_(body_lookup_ok),
    body_tf_(std::move(body_tf))
  {
  }

  bool lookupTransform(
    const std::string & target_frame,
    const std::string & source_frame,
    const robot_self_filter_pipeline::TimeStamp &,
    tf2::Transform & out) const override
  {
    (void)target_frame;
    if (source_frame == "sensor_frame") {
      if (!sensor_lookup_ok_) {
        return false;
      }
      out = sensor_tf_;
      return true;
    }

    if (!body_lookup_ok_) {
      return false;
    }

    out = body_tf_;
    return !source_frame.empty();
  }

private:
  tf2::Transform sensor_tf_;
  bool sensor_lookup_ok_ = true;
  bool body_lookup_ok_ = true;
  tf2::Transform body_tf_;
};

class NamedTransformProvider : public robot_self_filter_pipeline::TransformProvider
{
public:
  void set(const std::string & frame, const tf2::Transform & transform)
  {
    transforms_[frame] = transform;
  }

  void fail(const std::string & frame) {failures_.insert(frame);}

  std::size_t calls(const std::string & frame) const
  {
    const auto it = calls_.find(frame);
    return it == calls_.end() ? 0U : it->second;
  }

  bool lookupTransform(
    const std::string &,
    const std::string & source_frame,
    const robot_self_filter_pipeline::TimeStamp &,
    tf2::Transform & out) const override
  {
    ++calls_[source_frame];
    if (failures_.count(source_frame) != 0U) {
      return false;
    }
    const auto it = transforms_.find(source_frame);
    if (it == transforms_.end()) {
      return false;
    }
    out = it->second;
    return true;
  }

private:
  std::map<std::string, tf2::Transform> transforms_;
  std::set<std::string> failures_;
  mutable std::map<std::string, std::size_t> calls_;
};

robot_self_filter_model::CollisionBody makeSphereCollisionBody(
  const std::string & parent_frame,
  double radius,
  double scale = 1.0,
  double padding = 0.0)
{
  robot_self_filter_geometry::Sphere shape(radius);
  robot_self_filter_geometry::GeometryExpansion expansion;
  expansion.generic_scale = scale;
  expansion.generic_padding = padding;

  robot_self_filter_model::CollisionBody collision_body;
  collision_body.parent_frame = parent_frame;
  collision_body.body = robot_self_filter_geometry::createExpandedBodyFromShape(
    shape, expansion);
  return collision_body;
}

robot_self_filter_model::CollisionBodies makeSphereModel()
{
  robot_self_filter_model::CollisionBodies collision_bodies;
  collision_bodies.push_back(makeSphereCollisionBody("body_link", 1.0));
  return collision_bodies;
}

robot_self_filter_pipeline::FrameHeader makeHeader(const std::string & frame_id = "base_link")
{
  robot_self_filter_pipeline::FrameHeader header;
  header.frame_id = frame_id;
  return header;
}

TEST(FilterMaskCalculator, IntersectionFallbackReportsFilterModesWithoutConversion)
{
  robot_self_filter_pipeline::CheckGroup check_group(makeSphereModel());
  StaticTransformProvider tf_provider;
  const auto frame_header = makeHeader();
  check_group.updateFromTransforms(
    frame_header.frame_id, frame_header.time_stamp, tf_provider);

  robot_self_filter_pipeline::FilterMaskCalculator<pcl::PointXYZ> calculator(check_group);
  pcl::PointCloud<pcl::PointXYZ> input;
  input.points = {pcl::PointXYZ(0.0F, 0.0F, 0.0F)};
  input.width = 1U;
  input.height = 1U;

  robot_self_filter_pipeline::IntersectionFrameOptions options;
  options.origin = robot_self_filter_pipeline::SensorOriginType::None;
  options.origin_fallback_reason =
    robot_self_filter_pipeline::MaskFallbackReason::SensorOriginNone;
  std::vector<robot_self_filter_pipeline::MaskState> mask;
  calculator.computeMask(input, options, mask);

  const auto & run_info = calculator.getLastRunInfo();
  EXPECT_EQ(run_info.requested_mode, robot_self_filter_pipeline::FilterMode::Intersection);
  EXPECT_EQ(run_info.executed_mode, robot_self_filter_pipeline::FilterMode::Containment);
  EXPECT_EQ(
    run_info.fallback_reason,
    robot_self_filter_pipeline::MaskFallbackReason::SensorOriginNone);
}

TEST(MaskFilter, ContainmentRemovesInsidePoints)
{
  auto collision_bodies = makeSphereModel();
  StaticTransformProvider tf_provider;
  robot_self_filter_pipeline::FilterConfig config;
  config.mode = robot_self_filter_pipeline::FilterMode::Containment;
  config.keep_organized = false;
  config.removed_point_policy = robot_self_filter_pipeline::RemovedPointPolicy::NaN;

  robot_self_filter_pipeline::MaskFilter<pcl::PointXYZ> mask_filter(
    std::move(collision_bodies),
    config,
    tf_provider);

  pcl::PointCloud<pcl::PointXYZ> input;
  input.width = 3;
  input.height = 1;
  input.is_dense = true;
  input.points = {
    pcl::PointXYZ(0.0f, 0.0f, 0.0f),
    pcl::PointXYZ(2.0f, 0.0f, 0.0f),
    pcl::PointXYZ(3.0f, 0.0f, 0.0f),
  };

  pcl::PointCloud<pcl::PointXYZ> output;
  robot_self_filter_pipeline::FilterExecutionStats stats;
  ASSERT_TRUE(mask_filter.processFilter(makeHeader(), input, output, nullptr, &stats));

  ASSERT_EQ(output.points.size(), 2u);
  EXPECT_FLOAT_EQ(output.points[0].x, 2.0f);
  EXPECT_FLOAT_EQ(output.points[1].x, 3.0f);
  EXPECT_EQ(stats.mask_inside, 1u);
  EXPECT_EQ(stats.kept_points, 2u);
  EXPECT_FALSE(stats.passthrough);
}

TEST(MaskFilter, SensorTfFailurePassesThrough)
{
  auto collision_bodies = makeSphereModel();
  StaticTransformProvider tf_provider(tf2::Transform::getIdentity(), false, true);
  robot_self_filter_pipeline::FilterConfig config;
  config.mode = robot_self_filter_pipeline::FilterMode::Intersection;
  config.intersection.sensor_frame = "sensor_frame";
  config.intersection.min_sensor_dist = 0.01;

  robot_self_filter_pipeline::MaskFilter<pcl::PointXYZ> mask_filter(
    std::move(collision_bodies),
    config,
    tf_provider);

  pcl::PointCloud<pcl::PointXYZ> input;
  input.width = 2;
  input.height = 1;
  input.points = {
    pcl::PointXYZ(0.0f, 0.0f, 0.0f),
    pcl::PointXYZ(2.0f, 0.0f, 0.0f),
  };

  pcl::PointCloud<pcl::PointXYZ> output;
  robot_self_filter_pipeline::FilterExecutionStats stats;
  ASSERT_TRUE(mask_filter.processFilter(makeHeader(), input, output, nullptr, &stats));

  EXPECT_EQ(stats.requested_mode, robot_self_filter_pipeline::FilterMode::Intersection);
  EXPECT_EQ(stats.executed_mode, robot_self_filter_pipeline::FilterMode::Intersection);
  EXPECT_EQ(
    stats.fallback_reason,
    robot_self_filter_pipeline::MaskFallbackReason::SensorTfLookupFailed);
  EXPECT_TRUE(stats.passthrough);
  ASSERT_EQ(output.points.size(), input.points.size());
}

TEST(MaskFilter, NoActiveUnitsPassthroughsCurrentFrame)
{
  auto collision_bodies = makeSphereModel();
  StaticTransformProvider tf_provider(tf2::Transform::getIdentity(), true, false);
  robot_self_filter_pipeline::FilterConfig config;
  config.mode = robot_self_filter_pipeline::FilterMode::Containment;

  robot_self_filter_pipeline::MaskFilter<pcl::PointXYZ> mask_filter(
    std::move(collision_bodies),
    config,
    tf_provider);

  pcl::PointCloud<pcl::PointXYZ> input;
  input.width = 2;
  input.height = 1;
  input.points = {
    pcl::PointXYZ(0.5f, 0.0f, 0.0f),
    pcl::PointXYZ(2.0f, 0.0f, 0.0f),
  };

  pcl::PointCloud<pcl::PointXYZ> output;
  robot_self_filter_pipeline::FilterExecutionStats stats;
  ASSERT_TRUE(mask_filter.processFilter(makeHeader(), input, output, nullptr, &stats));

  ASSERT_EQ(output.points.size(), input.points.size());
  EXPECT_EQ(
    stats.fallback_reason,
    robot_self_filter_pipeline::MaskFallbackReason::IncompleteTransforms);
  EXPECT_TRUE(stats.passthrough);
  EXPECT_EQ(stats.kept_points, input.points.size());
}

TEST(MaskFilter, ProducesFinalKeepMask)
{
  auto collision_bodies = makeSphereModel();
  StaticTransformProvider tf_provider;
  robot_self_filter_pipeline::FilterConfig config;
  config.mode = robot_self_filter_pipeline::FilterMode::Containment;

  robot_self_filter_pipeline::MaskFilter<pcl::PointXYZ> mask_filter(
    std::move(collision_bodies), config, tf_provider);
  pcl::PointCloud<pcl::PointXYZ> input;
  input.width = 3;
  input.height = 1;
  input.points = {
    pcl::PointXYZ(0.0f, 0.0f, 0.0f),
    pcl::PointXYZ(2.0f, 0.0f, 0.0f),
    pcl::PointXYZ(0.5f, 0.0f, 0.0f),
  };
  pcl::PointCloud<pcl::PointXYZ> output;
  std::vector<std::uint8_t> keep_mask;
  ASSERT_TRUE(
    mask_filter.processFilter(
      makeHeader(), input, output, nullptr, nullptr, nullptr, &keep_mask));
  EXPECT_EQ(keep_mask, (std::vector<std::uint8_t>{0, 1, 0}));
}

TEST(MaskFilter, GeometryKeepMaskIncludesIsolatedPointsOutsideTheRobot)
{
  auto collision_bodies = makeSphereModel();
  StaticTransformProvider tf_provider;
  robot_self_filter_pipeline::FilterConfig config;
  config.mode = robot_self_filter_pipeline::FilterMode::Containment;

  robot_self_filter_pipeline::MaskFilter<pcl::PointXYZ> mask_filter(
    std::move(collision_bodies), config, tf_provider);
  pcl::PointCloud<pcl::PointXYZ> input;
  input.width = 4;
  input.height = 1;
  input.points = {
    pcl::PointXYZ(0.0f, 0.0f, 0.0f),
    pcl::PointXYZ(2.0f, 0.0f, 0.0f),
    pcl::PointXYZ(2.05f, 0.0f, 0.0f),
    pcl::PointXYZ(6.0f, 0.0f, 0.0f),
  };

  pcl::PointCloud<pcl::PointXYZ> output;
  std::vector<std::uint8_t> keep_mask;
  ASSERT_TRUE(
    mask_filter.processFilter(
      makeHeader(), input, output, nullptr, nullptr, nullptr,
      &keep_mask));
  EXPECT_EQ(keep_mask, (std::vector<std::uint8_t>{0, 1, 1, 1}));
  ASSERT_EQ(output.size(), 3U);
  EXPECT_FLOAT_EQ(output.back().x, 6.0F);
}

TEST(MaskFilter, FrameAttachedBoxAndEquivalentUrdfBoxProduceIdenticalMasks)
{
  const std::string urdf =
    R"(
<robot name="box_robot">
  <link name="box_link">
    <collision><geometry><box size="2 4 6"/></geometry></collision>
  </link>
</robot>)";
  robot_self_filter_model::UrdfModelSource urdf_source;
  urdf_source.robot_description = urdf;
  urdf_source.default_expansion.generic_scale = 1.0;
  urdf_source.default_expansion.generic_padding = 0.0;
  urdf_source.default_expansion.box_scale = {{1.0, 1.0, 1.0}};
  urdf_source.default_expansion.box_padding = {{0.0, 0.0, 0.0}};
  auto urdf_definitions =
    robot_self_filter_model::buildCollisionBodies(
    robot_self_filter_model::ModelSource(std::move(urdf_source)));

  robot_self_filter_model::FrameAttachedBox box;
  box.name = "equivalent";
  box.frame_id = "box_link";
  box.min = {{-1.0, -2.0, -3.0}};
  box.max = {{1.0, 2.0, 3.0}};
  auto attached_definitions =
    robot_self_filter_model::buildCollisionBodiesFromFrameAttachedBoxes({box});

  NamedTransformProvider transforms;
  transforms.set("box_link", tf2::Transform::getIdentity());
  robot_self_filter_pipeline::FilterConfig config;
  config.mode = robot_self_filter_pipeline::FilterMode::Containment;
  robot_self_filter_pipeline::MaskFilter<pcl::PointXYZ> urdf_mask_filter(
    std::move(urdf_definitions), config, transforms);
  robot_self_filter_pipeline::MaskFilter<pcl::PointXYZ> attached_mask_filter(
    std::move(attached_definitions), config, transforms);

  pcl::PointCloud<pcl::PointXYZ> input;
  input.points = {
    pcl::PointXYZ(0.0f, 0.0f, 0.0f),
    pcl::PointXYZ(1.0f, 2.0f, 3.0f),
    pcl::PointXYZ(1.01f, 0.0f, 0.0f),
    pcl::PointXYZ(-1.01f, 0.0f, 0.0f),
  };
  input.width = static_cast<std::uint32_t>(input.size());
  input.height = 1;
  pcl::PointCloud<pcl::PointXYZ> urdf_output;
  pcl::PointCloud<pcl::PointXYZ> attached_output;
  std::vector<std::uint8_t> urdf_keep;
  std::vector<std::uint8_t> attached_keep;
  ASSERT_TRUE(
    urdf_mask_filter.processFilter(
      makeHeader(), input, urdf_output, nullptr, nullptr, nullptr, &urdf_keep));
  ASSERT_TRUE(
    attached_mask_filter.processFilter(
      makeHeader(), input, attached_output, nullptr, nullptr, nullptr, &attached_keep));
  EXPECT_EQ(urdf_keep, attached_keep);
  // The current body API treats the exact mathematical surface as outside;
  // both model sources must retain that same boundary convention.
  EXPECT_EQ(attached_keep, (std::vector<std::uint8_t>{0, 1, 1, 1}));
  EXPECT_EQ(urdf_output.size(), attached_output.size());
}

TEST(MaskFilter, MultipleFrameAttachedBoxesInDifferentFramesFormAUnion)
{
  robot_self_filter_model::FrameAttachedBox left;
  left.name = "left";
  left.frame_id = "left_frame";
  left.min = {{-0.25, -0.25, -0.25}};
  left.max = {{0.25, 0.25, 0.25}};
  auto right = left;
  right.name = "right";
  right.frame_id = "right_frame";

  NamedTransformProvider transforms;
  tf2::Transform left_tf = tf2::Transform::getIdentity();
  left_tf.setOrigin(tf2::Vector3(-1.0, 0.0, 0.0));
  transforms.set("left_frame", left_tf);
  tf2::Transform right_tf = tf2::Transform::getIdentity();
  right_tf.setOrigin(tf2::Vector3(1.0, 0.0, 0.0));
  transforms.set("right_frame", right_tf);
  robot_self_filter_pipeline::FilterConfig config;
  robot_self_filter_pipeline::MaskFilter<pcl::PointXYZ> mask_filter(
    robot_self_filter_model::buildCollisionBodiesFromFrameAttachedBoxes({left, right}),
    config,
    transforms);

  pcl::PointCloud<pcl::PointXYZ> input;
  input.points = {
    pcl::PointXYZ(-1.0f, 0.0f, 0.0f),
    pcl::PointXYZ(0.0f, 0.0f, 0.0f),
    pcl::PointXYZ(1.0f, 0.0f, 0.0f),
  };
  input.width = 3;
  input.height = 1;
  pcl::PointCloud<pcl::PointXYZ> output;
  std::vector<std::uint8_t> keep;
  ASSERT_TRUE(
    mask_filter.processFilter(
      makeHeader(), input, output, nullptr, nullptr, nullptr, &keep));
  EXPECT_EQ(keep, (std::vector<std::uint8_t>{0, 1, 0}));
}

TEST(MaskFilter, OneMissingRequiredBodyTransformDisablesAllFiltering)
{
  std::vector<robot_self_filter_model::CollisionBody> definitions;
  definitions.push_back(makeSphereCollisionBody("active_link", 1.0));
  definitions.push_back(makeSphereCollisionBody("missing_link", 0.5));
  NamedTransformProvider transforms;
  transforms.set("active_link", tf2::Transform::getIdentity());
  transforms.fail("missing_link");
  robot_self_filter_pipeline::FilterConfig config;
  robot_self_filter_pipeline::MaskFilter<pcl::PointXYZ> mask_filter(
    robot_self_filter_model::CollisionBodies(std::move(definitions)), config, transforms);

  pcl::PointCloud<pcl::PointXYZ> input;
  input.points = {pcl::PointXYZ(0.0f, 0.0f, 0.0f)};
  input.width = 1;
  input.height = 1;
  pcl::PointCloud<pcl::PointXYZ> output;
  robot_self_filter_pipeline::FilterExecutionStats stats;
  ASSERT_TRUE(mask_filter.processFilter(makeHeader(), input, output, nullptr, &stats));
  EXPECT_TRUE(stats.passthrough);
  EXPECT_EQ(
    stats.fallback_reason,
    robot_self_filter_pipeline::MaskFallbackReason::IncompleteTransforms);
  ASSERT_EQ(output.size(), 1U);
  EXPECT_FLOAT_EQ(output.front().x, 0.0F);
}

TEST(MaskFilter, DynamicBodyTransformIsRefreshedEveryFrame)
{
  NamedTransformProvider transforms;
  transforms.set("body_link", tf2::Transform::getIdentity());
  robot_self_filter_pipeline::FilterConfig config;
  robot_self_filter_pipeline::MaskFilter<pcl::PointXYZ> mask_filter(
    makeSphereModel(), config, transforms);
  pcl::PointCloud<pcl::PointXYZ> input;
  input.points = {
    pcl::PointXYZ(0.0f, 0.0f, 0.0f),
    pcl::PointXYZ(2.0f, 0.0f, 0.0f),
  };
  input.width = 2;
  input.height = 1;
  pcl::PointCloud<pcl::PointXYZ> output;
  std::vector<std::uint8_t> keep;
  ASSERT_TRUE(
    mask_filter.processFilter(
      makeHeader(), input, output, nullptr, nullptr, nullptr, &keep));
  EXPECT_EQ(keep, (std::vector<std::uint8_t>{0, 1}));

  tf2::Transform moved = tf2::Transform::getIdentity();
  moved.setOrigin(tf2::Vector3(2.0, 0.0, 0.0));
  transforms.set("body_link", moved);
  ASSERT_TRUE(
    mask_filter.processFilter(
      makeHeader(), input, output, nullptr, nullptr, nullptr, &keep));
  EXPECT_EQ(keep, (std::vector<std::uint8_t>{1, 0}));
}

TEST(MaskFilter, OrganizedGeometryFilterPreservesLayoutAndUsesNanPolicy)
{
  auto collision_bodies = makeSphereModel();
  StaticTransformProvider tf_provider;
  robot_self_filter_pipeline::FilterConfig config;
  config.mode = robot_self_filter_pipeline::FilterMode::Containment;
  config.keep_organized = true;
  config.removed_point_policy = robot_self_filter_pipeline::RemovedPointPolicy::NaN;

  robot_self_filter_pipeline::MaskFilter<pcl::PointXYZ> mask_filter(
    std::move(collision_bodies),
    config,
    tf_provider);

  pcl::PointCloud<pcl::PointXYZ> input;
  input.width = 2;
  input.height = 2;
  input.is_dense = true;
  input.points = {
    pcl::PointXYZ(0.0f, 0.0f, 0.0f),
    pcl::PointXYZ(2.0f, 0.0f, 0.0f),
    pcl::PointXYZ(2.05f, 0.0f, 0.0f),
    pcl::PointXYZ(6.0f, 0.0f, 0.0f),
  };

  pcl::PointCloud<pcl::PointXYZ> output;
  robot_self_filter_pipeline::FilterExecutionStats stats;
  ASSERT_TRUE(mask_filter.processFilter(makeHeader(), input, output, nullptr, &stats));

  ASSERT_EQ(output.width, input.width);
  ASSERT_EQ(output.height, input.height);
  ASSERT_EQ(output.points.size(), input.points.size());
  EXPECT_TRUE(std::isnan(output.points[0].x));
  EXPECT_FLOAT_EQ(output.points[3].x, 6.0f);
  EXPECT_FLOAT_EQ(output.points[1].x, 2.0f);
  EXPECT_FLOAT_EQ(output.points[2].x, 2.05f);
  EXPECT_FALSE(output.is_dense);
  EXPECT_EQ(stats.removed_points, 1u);
  EXPECT_EQ(stats.kept_points, 3u);
}

TEST(MaskFilter, OrganizedZeroPolicyWritesZeros)
{
  auto collision_bodies = makeSphereModel();
  StaticTransformProvider tf_provider;
  robot_self_filter_pipeline::FilterConfig config;
  config.mode = robot_self_filter_pipeline::FilterMode::Containment;
  config.keep_organized = true;
  config.removed_point_policy = robot_self_filter_pipeline::RemovedPointPolicy::Zero;

  robot_self_filter_pipeline::MaskFilter<pcl::PointXYZ> mask_filter(
    std::move(collision_bodies),
    config,
    tf_provider);

  pcl::PointCloud<pcl::PointXYZ> input;
  input.width = 2;
  input.height = 1;
  input.points = {
    pcl::PointXYZ(0.0f, 0.0f, 0.0f),
    pcl::PointXYZ(2.0f, 1.0f, -1.0f),
  };

  pcl::PointCloud<pcl::PointXYZ> output;
  robot_self_filter_pipeline::FilterExecutionStats stats;
  ASSERT_TRUE(mask_filter.processFilter(makeHeader(), input, output, nullptr, &stats));

  ASSERT_EQ(output.points.size(), 2u);
  EXPECT_FLOAT_EQ(output.points[0].x, 0.0f);
  EXPECT_FLOAT_EQ(output.points[0].y, 0.0f);
  EXPECT_FLOAT_EQ(output.points[0].z, 0.0f);
  EXPECT_FLOAT_EQ(output.points[1].x, 2.0f);
}

TEST(CheckGroup, TakesOwnershipOfExactExpandedBodyPointer)
{
  auto collision_bodies = makeSphereModel();
  ASSERT_TRUE(collision_bodies.front().body);
  auto * const built_body = collision_bodies.front().body.get();
  EXPECT_EQ(built_body->getPose(), tf2::Transform::getIdentity());

  robot_self_filter_pipeline::CheckGroup check_group(std::move(collision_bodies));
  ASSERT_EQ(check_group.units().size(), 1U);
  EXPECT_EQ(check_group.units().front().body.get(), built_body);

  tf2::Transform body_tf;
  body_tf.setIdentity();
  body_tf.setOrigin(tf2::Vector3(1.0, 2.0, 3.0));
  StaticTransformProvider tf_provider(tf2::Transform::getIdentity(), true, true, body_tf);
  check_group.updateFromTransforms(
    "base_link", robot_self_filter_pipeline::TimeStamp {}, tf_provider);

  EXPECT_EQ(check_group.units().front().body.get(), built_body);
  EXPECT_DOUBLE_EQ(built_body->getPose().getOrigin().x(), 1.0);
  EXPECT_DOUBLE_EQ(built_body->getPose().getOrigin().y(), 2.0);
  EXPECT_DOUBLE_EQ(built_body->getPose().getOrigin().z(), 3.0);
}

TEST(CheckGroup, UpdateFromTransformsActivatesUnitsAndBuildsMergedBounds)
{
  auto collision_bodies = makeSphereModel();
  robot_self_filter_pipeline::CheckGroup check_group(std::move(collision_bodies));

  tf2::Transform body_tf;
  body_tf.setIdentity();
  body_tf.setOrigin(tf2::Vector3(1.0, 2.0, 3.0));
  StaticTransformProvider tf_provider(tf2::Transform::getIdentity(), true, true, body_tf);

  robot_self_filter_pipeline::TimeStamp time_stamp{};
  check_group.updateFromTransforms("base_link", time_stamp, tf_provider);

  ASSERT_EQ(check_group.activeUnitCount(), 1u);
  ASSERT_EQ(check_group.activeIndices().size(), 1u);
  EXPECT_EQ(check_group.activeIndices().front(), 0u);

  const auto & unit = check_group.units().front();
  ASSERT_TRUE(unit.active);
  ASSERT_TRUE(unit.body);
  EXPECT_EQ(unit.parent_frame, "body_link");
  EXPECT_DOUBLE_EQ(unit.body->getPose().getOrigin().x(), 1.0);
  EXPECT_DOUBLE_EQ(unit.body->getPose().getOrigin().y(), 2.0);
  EXPECT_DOUBLE_EQ(unit.body->getPose().getOrigin().z(), 3.0);
  EXPECT_DOUBLE_EQ(unit.bounding_sphere.center.x(), 1.0);
  EXPECT_DOUBLE_EQ(unit.bounding_sphere.center.y(), 2.0);
  EXPECT_DOUBLE_EQ(unit.bounding_sphere.center.z(), 3.0);
  EXPECT_DOUBLE_EQ(unit.bounding_sphere.radius, 1.0);
  EXPECT_DOUBLE_EQ(check_group.mergedBoundingSphere().center.x(), 1.0);
  EXPECT_DOUBLE_EQ(check_group.mergedBoundingSphere().center.y(), 2.0);
  EXPECT_DOUBLE_EQ(check_group.mergedBoundingSphere().center.z(), 3.0);
  EXPECT_DOUBLE_EQ(check_group.mergedBoundingSphere().radius, 1.0);
}

TEST(CheckGroup, OwnsOnlyTheFinalExpandedBody)
{
  auto definition = makeSphereCollisionBody("body_link", 1.0, 2.0, 0.5);
  auto * const built_body = definition.body.get();
  std::vector<robot_self_filter_model::CollisionBody> definitions;
  definitions.push_back(std::move(definition));
  robot_self_filter_pipeline::CheckGroup check_group(
    robot_self_filter_model::CollisionBodies(std::move(definitions)));

  NamedTransformProvider transforms;
  transforms.set("body_link", tf2::Transform::getIdentity());
  check_group.updateFromTransforms(
    "base_link", robot_self_filter_pipeline::TimeStamp {}, transforms);

  ASSERT_EQ(check_group.units().size(), 1U);
  const auto & unit = check_group.units().front();
  EXPECT_EQ(unit.body.get(), built_body);
  const auto * expanded_sphere =
    dynamic_cast<const robot_self_filter_geometry::SphereBody *>(unit.body.get());
  ASSERT_NE(expanded_sphere, nullptr);
  EXPECT_DOUBLE_EQ(expanded_sphere->getScaledRadius(), 2.5);
  EXPECT_DOUBLE_EQ(unit.bounding_sphere.radius, 2.5);
}

TEST(CheckGroup, ComposesDynamicParentTransformWithStaticPoseInParent)
{
  auto definition = makeSphereCollisionBody("parent_frame", 1.0);
  definition.pose_in_parent.setOrigin(tf2::Vector3(2.0, 0.0, 0.0));
  std::vector<robot_self_filter_model::CollisionBody> definitions;
  definitions.push_back(std::move(definition));
  robot_self_filter_pipeline::CheckGroup check_group(
    robot_self_filter_model::CollisionBodies(std::move(definitions)));

  tf2::Quaternion parent_rotation;
  parent_rotation.setRPY(0.0, 0.0, 1.5707963267948966);
  const tf2::Transform parent_transform(
    parent_rotation, tf2::Vector3(1.0, 2.0, 3.0));
  NamedTransformProvider transforms;
  transforms.set("parent_frame", parent_transform);

  check_group.updateFromTransforms(
    "base_link", robot_self_filter_pipeline::TimeStamp {}, transforms);

  ASSERT_EQ(check_group.activeUnitCount(), 1U);
  const auto & pose = check_group.units().front().body->getPose();
  EXPECT_NEAR(pose.getOrigin().x(), 1.0, 1e-12);
  EXPECT_NEAR(pose.getOrigin().y(), 4.0, 1e-12);
  EXPECT_NEAR(pose.getOrigin().z(), 3.0, 1e-12);
}

TEST(CheckGroup, RejectsCollisionBodyWithoutBody)
{
  robot_self_filter_model::CollisionBody definition;
  definition.parent_frame = "body_link";
  definition.pose_in_parent.setIdentity();
  std::vector<robot_self_filter_model::CollisionBody> definitions;
  definitions.push_back(std::move(definition));

  EXPECT_THROW(
    {
      robot_self_filter_pipeline::CheckGroup check_group(
        robot_self_filter_model::CollisionBodies(std::move(definitions)));
      (void)check_group;
    },
    std::runtime_error);
}

TEST(CheckGroup, RejectsCollisionBodyWithoutParentFrame)
{
  auto definition = makeSphereCollisionBody("", 1.0);
  std::vector<robot_self_filter_model::CollisionBody> definitions;
  definitions.push_back(std::move(definition));

  EXPECT_THROW(
    {
      robot_self_filter_pipeline::CheckGroup check_group(
        robot_self_filter_model::CollisionBodies(std::move(definitions)));
      (void)check_group;
    },
    std::runtime_error);
}

TEST(CheckGroup, ConstructorSortsUnitsByFinalVolumeDescendingAndKeepsStableTies)
{
  std::vector<robot_self_filter_model::CollisionBody> definitions;
  definitions.push_back(makeSphereCollisionBody("small_a", 1.0));
  definitions.push_back(makeSphereCollisionBody("large", 2.0));
  definitions.push_back(makeSphereCollisionBody("small_b", 1.0));

  robot_self_filter_pipeline::CheckGroup check_group(
    robot_self_filter_model::CollisionBodies(std::move(definitions)));

  ASSERT_EQ(check_group.units().size(), 3u);
  EXPECT_EQ(check_group.units()[0].parent_frame, "large");
  EXPECT_EQ(check_group.units()[1].parent_frame, "small_a");
  EXPECT_EQ(check_group.units()[2].parent_frame, "small_b");
}

TEST(CheckGroup, MergedBoundsRemainStableWhenLargeSphereContainsSmallerBodies)
{
  std::vector<robot_self_filter_model::CollisionBody> definitions;
  definitions.push_back(makeSphereCollisionBody("large", 10.0));
  definitions.push_back(makeSphereCollisionBody("small", 1.0));
  robot_self_filter_pipeline::CheckGroup check_group(
    robot_self_filter_model::CollisionBodies(std::move(definitions)));

  NamedTransformProvider transforms;
  tf2::Transform large_tf;
  large_tf.setIdentity();
  transforms.set("large", large_tf);
  tf2::Transform small_tf;
  small_tf.setIdentity();
  small_tf.setOrigin(tf2::Vector3(1.0, 0.0, 0.0));
  transforms.set("small", small_tf);

  check_group.updateFromTransforms(
    "base_link", robot_self_filter_pipeline::TimeStamp{}, transforms);

  ASSERT_EQ(check_group.activeUnitCount(), 2u);
  const auto & merged = check_group.mergedBoundingSphere();
  EXPECT_DOUBLE_EQ(merged.center.x(), 0.0);
  EXPECT_DOUBLE_EQ(merged.center.y(), 0.0);
  EXPECT_DOUBLE_EQ(merged.center.z(), 0.0);
  EXPECT_DOUBLE_EQ(merged.radius, 10.0);
}

TEST(CheckGroup, CachesOneTransformLookupForBodiesSharingAFrame)
{
  std::vector<robot_self_filter_model::CollisionBody> definitions;
  definitions.push_back(makeSphereCollisionBody("shared_frame", 1.0));
  definitions.push_back(makeSphereCollisionBody("shared_frame", 0.5));
  robot_self_filter_pipeline::CheckGroup check_group(
    robot_self_filter_model::CollisionBodies(std::move(definitions)));
  NamedTransformProvider transforms;
  transforms.set("shared_frame", tf2::Transform::getIdentity());

  check_group.updateFromTransforms(
    "base_link", robot_self_filter_pipeline::TimeStamp{}, transforms);

  EXPECT_TRUE(check_group.transformsComplete());
  EXPECT_EQ(transforms.calls("shared_frame"), 1U);
}

TEST(CheckGroup, UpdateFromTransformsResetsInactiveStateAfterLookupFailure)
{
  auto collision_bodies = makeSphereModel();
  robot_self_filter_pipeline::CheckGroup check_group(std::move(collision_bodies));

  tf2::Transform body_tf;
  body_tf.setIdentity();
  body_tf.setOrigin(tf2::Vector3(1.0, 2.0, 3.0));
  StaticTransformProvider success_provider(tf2::Transform::getIdentity(), true, true, body_tf);
  StaticTransformProvider failure_provider(tf2::Transform::getIdentity(), true, false);

  robot_self_filter_pipeline::TimeStamp time_stamp{};
  check_group.updateFromTransforms("base_link", time_stamp, success_provider);
  ASSERT_EQ(check_group.activeUnitCount(), 1u);

  check_group.updateFromTransforms("base_link", time_stamp, failure_provider);

  ASSERT_EQ(check_group.activeUnitCount(), 0u);
  EXPECT_TRUE(check_group.activeIndices().empty());
  EXPECT_DOUBLE_EQ(check_group.mergedBoundingSphere().radius, 0.0);

  const auto & unit = check_group.units().front();
  EXPECT_FALSE(unit.active);
  ASSERT_TRUE(unit.body);
  EXPECT_DOUBLE_EQ(unit.body->getPose().getOrigin().x(), 0.0);
  EXPECT_DOUBLE_EQ(unit.body->getPose().getOrigin().y(), 0.0);
  EXPECT_DOUBLE_EQ(unit.body->getPose().getOrigin().z(), 0.0);
  EXPECT_DOUBLE_EQ(unit.bounding_sphere.radius, 0.0);
}

}  // namespace
