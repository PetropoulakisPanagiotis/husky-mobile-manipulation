#include <gtest/gtest.h>

#include <array>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include "hsky_self_filtering_core/geometry/body.h"
#include "hsky_self_filtering_core/geometry/geometry_expansion.h"
#include "hsky_self_filtering_core/model/collision_body.h"
#include "hsky_self_filtering_core/model/model_source.h"

namespace
{

static_assert(
  !std::is_copy_constructible<robot_self_filter_model::CollisionBody>::value,
  "CollisionBody must transfer body ownership rather than copy it");
static_assert(
  !std::is_copy_assignable<robot_self_filter_model::CollisionBody>::value,
  "CollisionBody must not copy body ownership during assignment");
static_assert(
  std::is_move_constructible<robot_self_filter_model::CollisionBody>::value,
  "CollisionBody must remain movable");
static_assert(
  std::is_move_assignable<robot_self_filter_model::CollisionBody>::value,
  "CollisionBody must remain move assignable");

robot_self_filter_model::ModelSource makeUrdfModelSource(
  std::string robot_description,
  robot_self_filter_model::UrdfModelSource urdf_source)
{
  urdf_source.robot_description = std::move(robot_description);
  return robot_self_filter_model::ModelSource(std::move(urdf_source));
}

TEST(ModelBuild, CollisionBodyDefaultsToIdentityPose)
{
  const robot_self_filter_model::CollisionBody collision_body;

  EXPECT_EQ(collision_body.pose_in_parent, tf2::Transform::getIdentity());
}

TEST(ModelBuild, BuildsExpandedCollisionBodiesFromUrdf)
{
  const std::string urdf =
    R"(
<robot name="test_robot">
  <link name="base_link"/>
  <link name="arm_link">
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><box size="1.0 2.0 3.0"/></geometry>
    </collision>
  </link>
  <joint name="arm_joint" type="fixed">
    <parent link="base_link"/>
    <child link="arm_link"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
  </joint>
</robot>
)";

  robot_self_filter_geometry::GeometryExpansion expansion;
  expansion.generic_scale = 1.0;
  expansion.generic_padding = 0.02;
  expansion.box_scale = std::array<double, 3>{{1.1, 1.2, 1.3}};
  expansion.box_padding = std::array<double, 3>{{0.1, 0.2, 0.3}};

  const auto collision_bodies =
    robot_self_filter_model::buildCollisionBodiesFromLinkExpansions(
    urdf,
    {{"arm_link", expansion}});

  ASSERT_EQ(collision_bodies.size(), 1u);
  const auto & collision_body = collision_bodies.front();
  EXPECT_EQ(collision_body.parent_frame, "arm_link");
  ASSERT_TRUE(collision_body.body);
  EXPECT_EQ(collision_body.body->getType(), robot_self_filter_geometry::BOX);
  EXPECT_EQ(collision_body.body->getPose(), tf2::Transform::getIdentity());
  const auto * box_body =
    dynamic_cast<const robot_self_filter_geometry::OrientedBoxBody *>(collision_body.body.get());
  ASSERT_NE(box_body, nullptr);
  EXPECT_DOUBLE_EQ(box_body->getScaledHalfLength(), 0.65);
  EXPECT_DOUBLE_EQ(box_body->getScaledHalfWidth(), 1.4);
  EXPECT_DOUBLE_EQ(box_body->getScaledHalfHeight(), 2.25);
}

TEST(ModelBuild, BuildsFinalExpandedCylinderBodyFromUrdf)
{
  const std::string urdf =
    R"(
<robot name="test_robot">
  <link name="mast_link">
    <collision>
      <origin xyz="0.1 0.2 0.3" rpy="0 0 0"/>
      <geometry><cylinder radius="1.0" length="2.0"/></geometry>
    </collision>
  </link>
</robot>)";

  robot_self_filter_geometry::GeometryExpansion expansion;
  expansion.cylinder_scale = {{2.0, 3.0}};
  expansion.cylinder_padding = {{0.5, 0.25}};
  const auto collision_bodies =
    robot_self_filter_model::buildCollisionBodiesFromLinkExpansions(
    urdf, {{"mast_link", expansion}});

  ASSERT_EQ(collision_bodies.size(), 1U);
  const auto & collision_body = collision_bodies.front();
  const auto * cylinder =
    dynamic_cast<const robot_self_filter_geometry::CylinderBody *>(
    collision_body.body.get());
  ASSERT_NE(cylinder, nullptr);
  EXPECT_DOUBLE_EQ(cylinder->getScaledRadius(), 2.5);
  EXPECT_DOUBLE_EQ(cylinder->getScaledHalfLength(), 3.25);
  EXPECT_GT(cylinder->computeVolume(), 0.0);
  EXPECT_EQ(cylinder->getPose(), tf2::Transform::getIdentity());
  EXPECT_DOUBLE_EQ(collision_body.pose_in_parent.getOrigin().x(), 0.1);
  EXPECT_DOUBLE_EQ(collision_body.pose_in_parent.getOrigin().y(), 0.2);
  EXPECT_DOUBLE_EQ(collision_body.pose_in_parent.getOrigin().z(), 0.3);
}

TEST(ModelBuild, RejectsEmptyRobotDescription)
{
  EXPECT_THROW(
    robot_self_filter_model::buildCollisionBodiesFromLinkExpansions(
      "", {{"arm_link", robot_self_filter_geometry::GeometryExpansion{}}}),
    std::runtime_error);
}

TEST(ModelBuild, BuildsOneBodyPerUrdfCollision)
{
  const std::string urdf =
    R"(
<robot name="test_robot">
  <link name="base_link">
    <collision>
      <origin xyz="1 0 0" rpy="0 0 0"/>
      <geometry><sphere radius="0.2"/></geometry>
    </collision>
    <collision>
      <origin xyz="0 2 0" rpy="0 0 0"/>
      <geometry><box size="1 2 3"/></geometry>
    </collision>
  </link>
</robot>)";

  const auto collision_bodies =
    robot_self_filter_model::buildCollisionBodiesFromLinkExpansions(
    urdf,
    {{"base_link", robot_self_filter_geometry::GeometryExpansion{}}});

  ASSERT_EQ(collision_bodies.size(), 2u);
  EXPECT_EQ(collision_bodies[0].parent_frame, "base_link");
  EXPECT_EQ(collision_bodies[1].parent_frame, "base_link");
  ASSERT_TRUE(collision_bodies[0].body);
  ASSERT_TRUE(collision_bodies[1].body);
  EXPECT_EQ(collision_bodies[0].body->getType(), robot_self_filter_geometry::SPHERE);
  EXPECT_EQ(collision_bodies[1].body->getType(), robot_self_filter_geometry::BOX);
  EXPECT_EQ(collision_bodies[0].body->getPose(), tf2::Transform::getIdentity());
  EXPECT_EQ(collision_bodies[1].body->getPose(), tf2::Transform::getIdentity());
  EXPECT_DOUBLE_EQ(collision_bodies[0].pose_in_parent.getOrigin().x(), 1.0);
  EXPECT_DOUBLE_EQ(collision_bodies[1].pose_in_parent.getOrigin().y(), 2.0);
}

TEST(ModelBuild, RejectsMissingLink)
{
  const std::string urdf = "<robot name='test'><link name='base_link'/></robot>";

  EXPECT_THROW(
    robot_self_filter_model::buildCollisionBodiesFromLinkExpansions(
      urdf, {{"missing_link", robot_self_filter_geometry::GeometryExpansion{}}}),
    std::runtime_error);
}

TEST(ModelBuild, RejectsLinkWithoutCollisionGeometry)
{
  const std::string urdf =
    R"(
<robot name="test_robot">
  <link name="base_link"/>
</robot>
)";

  EXPECT_THROW(
    robot_self_filter_model::buildCollisionBodiesFromLinkExpansions(
      urdf, {{"base_link", robot_self_filter_geometry::GeometryExpansion{}}}),
    std::runtime_error);
}

TEST(ModelBuild, RejectsEmptyLinkConfiguration)
{
  const std::string urdf = "<robot name='test'><link name='base_link'/></robot>";
  EXPECT_THROW(
    robot_self_filter_model::buildCollisionBodiesFromLinkExpansions(
      urdf,
      robot_self_filter_model::LinkExpansions{}),
    std::runtime_error);
}

TEST(ModelBuild, AutoDiscoversCollisionLinksAndAppliesSelection)
{
  const std::string urdf =
    R"(
<robot name="test_robot">
  <link name="base_link"/>
  <link name="body_link"><collision><geometry><box size="1 1 1"/></geometry></collision></link>
  <link name="arm_link"><collision><geometry><sphere radius="0.2"/></geometry></collision></link>
  <joint name="body_joint" type="fixed"><parent link="base_link"/><child link="body_link"/></joint>
  <joint name="arm_joint" type="fixed"><parent link="body_link"/><child link="arm_link"/></joint>
</robot>)";

  robot_self_filter_model::UrdfModelSource source;
  source.auto_discover_collision_links = true;
  source.include_links = {"body_link", "arm_link"};
  source.exclude_links = {"body_link"};
  source.default_expansion.generic_padding = 0.04;
  const auto collision_bodies = robot_self_filter_model::buildCollisionBodies(
    makeUrdfModelSource(urdf, source));

  ASSERT_EQ(collision_bodies.size(), 1u);
  EXPECT_EQ(collision_bodies.front().parent_frame, "arm_link");
  const auto * sphere_body = dynamic_cast<const robot_self_filter_geometry::SphereBody *>(
    collision_bodies.front().body.get());
  ASSERT_NE(sphere_body, nullptr);
  EXPECT_DOUBLE_EQ(sphere_body->getScaledRadius(), 0.24);
}

TEST(ModelBuild, MapsCompleteGeometryExpansionByLinkName)
{
  const std::string urdf =
    R"(
<robot name="test_robot">
  <link name="base_link">
    <collision><geometry><sphere radius="0.4"/></geometry></collision>
  </link>
  <link name="sensor_link">
    <collision><geometry><sphere radius="0.1"/></geometry></collision>
  </link>
  <joint name="sensor_joint" type="fixed">
    <parent link="base_link"/><child link="sensor_link"/>
  </joint>
</robot>)";

  robot_self_filter_model::UrdfModelSource source;
  source.default_expansion.generic_padding = 0.02;
  robot_self_filter_geometry::GeometryExpansion sensor_expansion;
  sensor_expansion.generic_padding = 0.07;
  source.link_expansions.emplace("sensor_link", sensor_expansion);

  const auto collision_bodies = robot_self_filter_model::buildCollisionBodies(
    makeUrdfModelSource(urdf, source));

  ASSERT_EQ(collision_bodies.size(), 2u);
  EXPECT_EQ(collision_bodies[0].parent_frame, "base_link");
  EXPECT_EQ(collision_bodies[1].parent_frame, "sensor_link");
  const auto * base_body = dynamic_cast<const robot_self_filter_geometry::SphereBody *>(
    collision_bodies[0].body.get());
  const auto * sensor_body = dynamic_cast<const robot_self_filter_geometry::SphereBody *>(
    collision_bodies[1].body.get());
  ASSERT_NE(base_body, nullptr);
  ASSERT_NE(sensor_body, nullptr);
  EXPECT_DOUBLE_EQ(base_body->getScaledRadius(), 0.42);
  EXPECT_DOUBLE_EQ(sensor_body->getScaledRadius(), 0.17);
}

TEST(ModelBuild, AddsPresentOptionalLinksAndSkipsMissingOptionalLinks)
{
  const std::string urdf =
    R"(
<robot name="test_robot">
  <link name="base_link"/>
  <link name="arm_link"><collision><geometry><box size="1 1 1"/></geometry></collision></link>
  <link name="camera_link"><collision><geometry><box size="0.1 0.2 0.3"/></geometry></collision></link>
  <joint name="arm_joint" type="fixed"><parent link="base_link"/><child link="arm_link"/></joint>
  <joint name="camera_joint" type="fixed"><parent link="arm_link"/><child link="camera_link"/></joint>
</robot>)";

  robot_self_filter_model::UrdfModelSource source;
  source.auto_discover_collision_links = false;
  source.include_links = {"arm_link"};
  source.optional_include_links = {"camera_link", "camera_not_installed"};

  const auto collision_bodies = robot_self_filter_model::buildCollisionBodies(
    makeUrdfModelSource(urdf, source));

  ASSERT_EQ(collision_bodies.size(), 2u);
  EXPECT_EQ(collision_bodies[0].parent_frame, "arm_link");
  EXPECT_EQ(collision_bodies[1].parent_frame, "camera_link");
}

TEST(ModelBuild, StillRejectsMissingRequiredLinkWhenOptionalLinksAreConfigured)
{
  const std::string urdf =
    R"(
<robot name="test_robot">
  <link name="base_link"/>
  <link name="camera_link"><collision><geometry><box size="0.1 0.2 0.3"/></geometry></collision></link>
  <joint name="camera_joint" type="fixed"><parent link="base_link"/><child link="camera_link"/></joint>
</robot>)";

  robot_self_filter_model::UrdfModelSource source;
  source.auto_discover_collision_links = false;
  source.include_links = {"required_arm_link"};
  source.optional_include_links = {"camera_link"};

  EXPECT_THROW(
    robot_self_filter_model::buildCollisionBodies(makeUrdfModelSource(urdf, source)),
    std::runtime_error);
}

TEST(ModelBuild, BuildsMultipleExactFrameAttachedBoxes)
{
  robot_self_filter_model::FrameAttachedBox chassis;
  chassis.name = "chassis";
  chassis.frame_id = "base_footprint";
  chassis.min = {{-0.5, -0.3, 0.0}};
  chassis.max = {{0.6, 0.3, 0.8}};

  robot_self_filter_model::FrameAttachedBox rack;
  rack.name = "rack";
  rack.frame_id = "base_footprint";
  rack.min = {{-0.1, -0.2, 0.8}};
  rack.max = {{0.3, 0.2, 1.3}};

  const auto collision_bodies = robot_self_filter_model::buildCollisionBodiesFromFrameAttachedBoxes(
    {chassis, rack});
  ASSERT_EQ(collision_bodies.size(), 2u);
  for (const auto & collision_body : collision_bodies) {
    EXPECT_EQ(collision_body.parent_frame, "base_footprint");
    ASSERT_TRUE(collision_body.body);
    EXPECT_EQ(collision_body.body->getType(), robot_self_filter_geometry::BOX);
    EXPECT_EQ(collision_body.body->getPose(), tf2::Transform::getIdentity());
  }
  const auto * chassis_body = dynamic_cast<const robot_self_filter_geometry::OrientedBoxBody *>(
    collision_bodies[0].body.get());
  ASSERT_NE(chassis_body, nullptr);
  EXPECT_DOUBLE_EQ(chassis_body->getScaledHalfLength(), 0.55);
  EXPECT_DOUBLE_EQ(chassis_body->getScaledHalfWidth(), 0.3);
  EXPECT_DOUBLE_EQ(chassis_body->getScaledHalfHeight(), 0.4);
  EXPECT_DOUBLE_EQ(collision_bodies[0].pose_in_parent.getOrigin().x(), 0.05);
  EXPECT_DOUBLE_EQ(collision_bodies[0].pose_in_parent.getOrigin().y(), 0.0);
  EXPECT_DOUBLE_EQ(collision_bodies[0].pose_in_parent.getOrigin().z(), 0.4);
}

TEST(ModelBuild, MovingCollisionBodiesTransfersTheExactBodyPointer)
{
  robot_self_filter_model::FrameAttachedBox box;
  box.name = "chassis";
  box.frame_id = "base_footprint";
  box.min = {{-0.5, -0.25, 0.0}};
  box.max = {{0.5, 0.25, 0.5}};

  robot_self_filter_model::CollisionBodies source =
    robot_self_filter_model::buildCollisionBodiesFromFrameAttachedBoxes({box});
  ASSERT_EQ(source.size(), 1U);
  auto * const body = source.front().body.get();

  robot_self_filter_model::CollisionBodies destination(std::move(source));

  ASSERT_EQ(destination.size(), 1U);
  EXPECT_EQ(destination.front().body.get(), body);
}

TEST(ModelBuild, ModelSourceBuildsUrdfBodies)
{
  robot_self_filter_model::UrdfModelSource urdf_source;
  urdf_source.robot_description =
    R"(
<robot name="test_robot">
  <link name="base_link">
    <collision><geometry><box size="1 2 3"/></geometry></collision>
  </link>
</robot>)";

  const auto collision_bodies = robot_self_filter_model::buildCollisionBodies(
    robot_self_filter_model::ModelSource(std::move(urdf_source)));

  ASSERT_EQ(collision_bodies.size(), 1u);
  EXPECT_EQ(collision_bodies.front().parent_frame, "base_link");
  ASSERT_TRUE(collision_bodies.front().body);
  EXPECT_EQ(collision_bodies.front().body->getType(), robot_self_filter_geometry::BOX);
}

TEST(ModelBuild, ModelSourceBuildsFrameAttachedBoxBodies)
{
  robot_self_filter_model::FrameAttachedBox box;
  box.name = "chassis";
  box.frame_id = "base_footprint";
  box.min = {{-0.5, -0.25, 0.0}};
  box.max = {{0.5, 0.25, 0.5}};

  robot_self_filter_model::FrameAttachedBoxModelSource attached_box_source;
  attached_box_source.boxes = {box};

  const auto collision_bodies = robot_self_filter_model::buildCollisionBodies(
    robot_self_filter_model::ModelSource(std::move(attached_box_source)));

  ASSERT_EQ(collision_bodies.size(), 1u);
  EXPECT_EQ(collision_bodies.front().parent_frame, "base_footprint");
  ASSERT_TRUE(collision_bodies.front().body);
  EXPECT_EQ(collision_bodies.front().body->getType(), robot_self_filter_geometry::BOX);
}

TEST(ModelBuild, ModelSourceCannotRepresentAnUnknownSource)
{
  static_assert(
    !std::is_constructible<robot_self_filter_model::ModelSource, std::string>::value,
    "ModelSource must only contain a supported source alternative");
}

}  // namespace

TEST(ModelBuild, UrdfCanAppendExactStaticEnvelopeWithoutApplyingUrdfPadding)
{
  robot_self_filter_model::UrdfModelSource source;
  source.robot_description = R"(<robot name="combined"><link name="arm_link">
    <collision><geometry><box size="1 1 1"/></geometry></collision>
    </link></robot>)";
  source.default_expansion.generic_scale = 1.0;
  source.default_expansion.box_padding = {{0.2, 0.2, 0.2}};
  robot_self_filter_model::FrameAttachedBox box;
  box.name = "envelope";
  box.frame_id = "base_footprint";
  box.min = {{-0.735, -0.460, 0.0}};
  box.max = {{0.625, 0.460, 1.360}};
  source.attached_boxes.push_back(box);
  const auto bodies = robot_self_filter_model::buildCollisionBodies(source);
  ASSERT_EQ(bodies.size(), 2U);
  EXPECT_EQ(bodies[0].parent_frame, "arm_link");
  EXPECT_EQ(bodies[1].parent_frame, "base_footprint");
  const auto * arm = dynamic_cast<const robot_self_filter_geometry::OrientedBoxBody *>(bodies[0].body.get());
  const auto * envelope = dynamic_cast<const robot_self_filter_geometry::OrientedBoxBody *>(bodies[1].body.get());
  ASSERT_NE(arm, nullptr);
  ASSERT_NE(envelope, nullptr);
  EXPECT_DOUBLE_EQ(arm->getScaledHalfLength(), 0.7);
  EXPECT_DOUBLE_EQ(envelope->getScaledHalfLength(), 0.680);
  EXPECT_DOUBLE_EQ(envelope->getScaledHalfWidth(), 0.460);
  EXPECT_DOUBLE_EQ(envelope->getScaledHalfHeight(), 0.680);
  EXPECT_NEAR(bodies[1].pose_in_parent.getOrigin().x(), -0.055, 1.0e-12);
}
