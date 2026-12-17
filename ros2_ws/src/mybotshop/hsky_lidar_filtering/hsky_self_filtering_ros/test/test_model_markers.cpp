// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#include <gtest/gtest.h>

#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <visualization_msgs/msg/marker.hpp>

#include "common/marker/model_markers.hpp"
#include "hsky_self_filtering_core/geometry/body_factory.h"
#include "hsky_self_filtering_core/geometry/shape.h"
#include "hsky_self_filtering_core/model/collision_body.h"
#include "hsky_self_filtering_core/model/model_source.h"

namespace
{

TEST(ModelMarkers, FrameAttachedBoxPreservesFramePoseAndDimensions)
{
  robot_self_filter_model::FrameAttachedBoxModelSource attached_box_source;
  robot_self_filter_model::FrameAttachedBox box;
  box.name = "lower_vehicle";
  box.frame_id = "base_footprint";
  box.min = {{-0.510, -0.450, 0.0}};
  box.max = {{0.513, 0.450, 0.401605}};
  attached_box_source.boxes.push_back(box);
  const robot_self_filter_model::ModelSource model_source = attached_box_source;
  const auto collision_bodies = robot_self_filter_model::buildCollisionBodies(model_source);

  const auto markers = robot_self_filter_ros::makeModelMarkers(
    model_source, collision_bodies);

  ASSERT_EQ(collision_bodies.size(), 1U);
  ASSERT_EQ(markers.markers.size(), 1U);
  const auto & marker = markers.markers.front();
  EXPECT_EQ(marker.header.frame_id, "base_footprint");
  EXPECT_EQ(marker.header.stamp.sec, 0);
  EXPECT_EQ(marker.header.stamp.nanosec, 0U);
  EXPECT_TRUE(marker.frame_locked);
  EXPECT_EQ(marker.ns, "self_filter_attached_boxes");
  EXPECT_EQ(marker.id, 0);
  EXPECT_EQ(marker.type, visualization_msgs::msg::Marker::CUBE);
  EXPECT_EQ(marker.action, visualization_msgs::msg::Marker::ADD);
  EXPECT_NEAR(marker.pose.position.x, 0.0015, 1e-12);
  EXPECT_NEAR(marker.pose.position.y, 0.0, 1e-12);
  EXPECT_NEAR(marker.pose.position.z, 0.2008025, 1e-12);
  EXPECT_NEAR(marker.scale.x, 1.023, 1e-12);
  EXPECT_NEAR(marker.scale.y, 0.9, 1e-12);
  EXPECT_NEAR(marker.scale.z, 0.401605, 1e-12);
}

TEST(ModelMarkers, UrdfBoxPreservesResetFramePoseAndDimensions)
{
  const robot_self_filter_model::ModelSource model_source =
    robot_self_filter_model::UrdfModelSource {};
  robot_self_filter_model::CollisionBodies collision_bodies;
  robot_self_filter_model::CollisionBody collision_body;
  collision_body.parent_frame = "arm_link5";
  const robot_self_filter_geometry::BoxShape shape(0.2, 0.3, 0.4);
  collision_body.body = robot_self_filter_geometry::createBodyFromShape(shape);
  ASSERT_TRUE(collision_body.body);

  tf2::Quaternion rotation;
  rotation.setRPY(0.1, -0.2, 0.3);
  collision_body.pose_in_parent =
    tf2::Transform(rotation, tf2::Vector3(0.4, -0.5, 0.6));
  collision_bodies.push_back(std::move(collision_body));

  const auto markers = robot_self_filter_ros::makeModelMarkers(
    model_source, collision_bodies);

  ASSERT_EQ(markers.markers.size(), 2U);
  EXPECT_EQ(markers.markers.front().action, visualization_msgs::msg::Marker::DELETEALL);
  EXPECT_EQ(markers.markers.front().header.frame_id, "arm_link5");

  const auto & marker = markers.markers.back();
  EXPECT_EQ(marker.header.frame_id, "arm_link5");
  EXPECT_EQ(marker.header.stamp.sec, 0);
  EXPECT_EQ(marker.header.stamp.nanosec, 0U);
  EXPECT_TRUE(marker.frame_locked);
  EXPECT_EQ(marker.ns, "self_filter_shapes");
  EXPECT_EQ(marker.id, 0);
  EXPECT_EQ(marker.type, visualization_msgs::msg::Marker::CUBE);
  EXPECT_EQ(marker.action, visualization_msgs::msg::Marker::ADD);
  EXPECT_NEAR(marker.pose.position.x, 0.4, 1e-12);
  EXPECT_NEAR(marker.pose.position.y, -0.5, 1e-12);
  EXPECT_NEAR(marker.pose.position.z, 0.6, 1e-12);
  EXPECT_NEAR(marker.pose.orientation.x, rotation.x(), 1e-12);
  EXPECT_NEAR(marker.pose.orientation.y, rotation.y(), 1e-12);
  EXPECT_NEAR(marker.pose.orientation.z, rotation.z(), 1e-12);
  EXPECT_NEAR(marker.pose.orientation.w, rotation.w(), 1e-12);
  EXPECT_NEAR(marker.scale.x, 0.2, 1e-12);
  EXPECT_NEAR(marker.scale.y, 0.3, 1e-12);
  EXPECT_NEAR(marker.scale.z, 0.4, 1e-12);

  std::set<std::pair<std::string, int>> marker_keys;
  for (const auto & entry : markers.markers) {
    EXPECT_TRUE(marker_keys.emplace(entry.ns, entry.id).second)
      << "duplicate RViz marker namespace/ID";
  }
}

TEST(ModelMarkers, RejectsMissingUrdfBodyThroughPublicEntryPoint)
{
  const robot_self_filter_model::ModelSource model_source =
    robot_self_filter_model::UrdfModelSource {};
  robot_self_filter_model::CollisionBodies collision_bodies(1U);
  collision_bodies.front().parent_frame = "invalid_link";

  EXPECT_THROW(
    robot_self_filter_ros::makeModelMarkers(model_source, collision_bodies),
    std::runtime_error);
}

TEST(ModelMarkers, UrdfMeshReadsExistingBodyTrianglesWithoutReplacingIt)
{
  const robot_self_filter_model::ModelSource model_source =
    robot_self_filter_model::UrdfModelSource {};
  const std::vector<tf2::Vector3> vertices{
    tf2::Vector3(0.0, 0.0, 0.0),
    tf2::Vector3(1.0, 0.0, 0.0),
    tf2::Vector3(0.0, 1.0, 0.0),
    tf2::Vector3(0.0, 0.0, 1.0)};
  const auto shape = robot_self_filter_geometry::createMeshFromVertices(
    vertices,
    {0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3});
  ASSERT_TRUE(shape);

  robot_self_filter_model::CollisionBodies collision_bodies;
  robot_self_filter_model::CollisionBody collision_body;
  collision_body.parent_frame = "mesh_link";
  collision_body.body = robot_self_filter_geometry::createBodyFromShape(*shape);
  ASSERT_TRUE(collision_body.body);
  collision_bodies.push_back(std::move(collision_body));

  const auto * const existing_body = collision_bodies.front().body.get();
  const auto * const mesh_body =
    dynamic_cast<const robot_self_filter_geometry::ConvexMeshBody *>(existing_body);
  ASSERT_NE(mesh_body, nullptr);

  const auto markers = robot_self_filter_ros::makeModelMarkers(
    model_source, collision_bodies);

  EXPECT_EQ(collision_bodies.front().body.get(), existing_body);
  ASSERT_EQ(markers.markers.size(), 2U);
  const auto & marker = markers.markers.back();
  EXPECT_EQ(marker.header.frame_id, "mesh_link");
  EXPECT_EQ(marker.type, visualization_msgs::msg::Marker::TRIANGLE_LIST);
  ASSERT_EQ(marker.points.size(), mesh_body->getTriangles().size());
  for (std::size_t index = 0U; index < marker.points.size(); ++index) {
    const tf2::Vector3 & expected =
      mesh_body->getScaledVertices()[mesh_body->getTriangles()[index]];
    EXPECT_DOUBLE_EQ(marker.points[index].x, expected.x());
    EXPECT_DOUBLE_EQ(marker.points[index].y, expected.y());
    EXPECT_DOUBLE_EQ(marker.points[index].z, expected.z());
  }
}

}  // namespace
