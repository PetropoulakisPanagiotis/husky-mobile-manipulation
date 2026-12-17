// SPDX-License-Identifier: BSD-3-Clause
#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "hsky_self_filtering_core/model/visual_ray_model.h"

namespace
{
using robot_self_filter_model::UrdfModelSource;
using robot_self_filter_model::buildVisualRayModel;
const tf2::Vector3 origin(0, 0, 0), forward(1, 0, 0);

UrdfModelSource withVisuals(const std::string & visuals)
{
  UrdfModelSource source;
  source.robot_description = "<robot name='test'><link name='wrist'>" + visuals +
    "<collision><geometry><sphere radius='0.1'/></geometry></collision></link></robot>";
  return source;
}

TEST(VisualRayModel, ClosestSurfaceUsesVisualOriginAndCloudStampPose)
{
  auto source = withVisuals(
    "<visual><origin xyz='1 0 0'/><geometry><sphere radius='0.1'/></geometry></visual>"
    "<visual><origin xyz='0.5 0 0'/><geometry><box size='0.04 0.2 0.2'/></geometry></visual>");
  source.default_expansion.generic_padding = 0.5;  // Visual surfaces use authored sizes.
  auto model = buildVisualRayModel(source);
  EXPECT_EQ(model->linkNames(), (std::vector<std::string>{"wrist"}));
  EXPECT_NEAR(model->firstHit(origin, forward, 0.30, 2), 0.48, 1e-12);
  EXPECT_NEAR(model->firstHit(origin, forward, 0.50, 2), 0.52, 1e-12);
  EXPECT_NEAR(model->firstHit(origin, forward, 0.53, 2), 0.90, 1e-12);
  EXPECT_TRUE(std::isinf(model->firstHit(origin, forward, 0.30, 0.47)));

  tf2::Quaternion rotation(tf2::Vector3(0, 0, 1), std::acos(-1.0) * 0.5);
  model->setLinkPose(0, tf2::Transform(rotation, tf2::Vector3(0, 0.5, 0)));
  EXPECT_TRUE(std::isinf(model->firstHit(origin, forward, 0.30, 2)));
  EXPECT_NEAR(model->firstHit(origin, tf2::Vector3(0, 1, 0), 0.30, 2), 0.98, 1e-12);
  EXPECT_GE(model->maximumRange(origin), 1.60 - 1e-12);
}

TEST(VisualRayModel, EndpointBroadPhaseFollowsPosedVisualBounds)
{
  auto model = buildVisualRayModel(withVisuals(
    "<visual><origin xyz='1 0 0'/><geometry><box size='2 0.125 0.25'/></geometry></visual>"));
  model->setLinkPose(0, tf2::Transform(
    tf2::Quaternion(tf2::Vector3(0, 0, 1), std::acos(-1.0) * 0.5), tf2::Vector3(4, 5, 2)));
  EXPECT_TRUE(model->mayContainSurface(tf2::Vector3(4, 6, 2), 0));
  EXPECT_TRUE(model->mayContainSurface(tf2::Vector3(4.125, 6, 2), 0.0625));
  EXPECT_FALSE(model->mayContainSurface(tf2::Vector3(4.135, 6, 2), 0.0625));
  // Each axis is close enough individually, but the nearest corner is farther away.
  EXPECT_FALSE(model->mayContainSurface(tf2::Vector3(4.1225, 6, 2.185), 0.0625));
  EXPECT_FALSE(model->mayContainSurface(origin, 0.0625));
}

TEST(VisualRayModel, CylinderSideAndCapsUseExactSurface)
{
  auto model = buildVisualRayModel(withVisuals(
    "<visual><origin xyz='1 0 0'/><geometry><cylinder radius='0.2' length='0.5'/>"
    "</geometry></visual>"));
  EXPECT_NEAR(model->firstHit(origin, forward, 0, 2), 0.8, 1e-12);
  EXPECT_NEAR(model->firstHit(origin, forward, 1, 2), 1.2, 1e-12);
  EXPECT_NEAR(model->firstHit(tf2::Vector3(1, 0, -1), tf2::Vector3(0, 0, 1), 0, 2), 0.75, 1e-12);
  EXPECT_TRUE(std::isinf(model->firstHit(tf2::Vector3(0, 0.21, 0), forward, 0, 2)));
}

TEST(VisualRayModel, RespectsLinkSelectionAndSkipsLinksWithoutVisuals)
{
  UrdfModelSource source;
  source.auto_discover_collision_links = false;
  source.include_links = {"wrist", "arm"};
  source.optional_include_links = {"camera"};
  source.robot_description = "<robot name='test'><link name='arm'/>"
    "<link name='wrist'><visual><geometry><sphere radius='0.1'/></geometry></visual></link>"
    "<link name='unselected'><visual><geometry><sphere radius='0.9'/></geometry></visual></link>"
    "<joint type='fixed' name='j'><parent link='arm'/><child link='wrist'/></joint>"
    "<joint type='fixed' name='k'><parent link='arm'/><child link='unselected'/></joint></robot>";
  auto model = buildVisualRayModel(source);
  EXPECT_EQ(model->linkNames(), (std::vector<std::string>{"wrist"}));
  EXPECT_NEAR(model->maximumRange(origin), 0.1, 1e-12);
}
}  // namespace
