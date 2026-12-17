// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <memory>
#include <stdexcept>
#include <vector>

#include "hsky_self_filtering_core/geometry/body_factory.h"
#include "hsky_self_filtering_core/geometry/shape.h"

namespace
{

using robot_self_filter_geometry::Body;
using robot_self_filter_geometry::BoundingSphere;
using robot_self_filter_geometry::BoxShape;
using robot_self_filter_geometry::OrientedBoxBody;
using robot_self_filter_geometry::ConvexMeshBody;
using robot_self_filter_geometry::Cylinder;
using robot_self_filter_geometry::CylinderBody;
using robot_self_filter_geometry::GeometryExpansion;
using robot_self_filter_geometry::Shape;
using robot_self_filter_geometry::Sphere;
using robot_self_filter_geometry::SphereBody;
using robot_self_filter_geometry::UNKNOWN_SHAPE;
using robot_self_filter_geometry::createBodyFromShape;
using robot_self_filter_geometry::createExpandedBodyFromShape;
using robot_self_filter_geometry::createMeshFromVertices;

std::vector<tf2::Vector3> makeUnitCubeVertices()
{
  return {
    tf2::Vector3(0.0, 0.0, 0.0),
    tf2::Vector3(1.0, 0.0, 0.0),
    tf2::Vector3(1.0, 1.0, 0.0),
    tf2::Vector3(0.0, 1.0, 0.0),
    tf2::Vector3(0.0, 0.0, 1.0),
    tf2::Vector3(1.0, 0.0, 1.0),
    tf2::Vector3(1.0, 1.0, 1.0),
    tf2::Vector3(0.0, 1.0, 1.0),
  };
}

std::vector<unsigned int> makeUnitCubeTriangles()
{
  return {
    0, 1, 2, 0, 2, 3,
    4, 6, 5, 4, 7, 6,
    0, 4, 5, 0, 5, 1,
    1, 5, 6, 1, 6, 2,
    2, 6, 7, 2, 7, 3,
    3, 7, 4, 3, 4, 0,
  };
}

GeometryExpansion makeNeutralExpansion()
{
  GeometryExpansion expansion;
  expansion.generic_padding = 0.0;
  expansion.box_padding = std::array<double, 3>{{0.0, 0.0, 0.0}};
  expansion.cylinder_padding = std::array<double, 2>{{0.0, 0.0}};
  return expansion;
}

class UnknownShape final : public Shape
{
public:
  UnknownShape()
  : Shape(UNKNOWN_SHAPE) {}

  std::unique_ptr<Shape> clone() const override
  {
    return std::make_unique<UnknownShape>();
  }
};

TEST(BodyFactory, GeometryExpansionDefaultsRetainExistingContract)
{
  const GeometryExpansion expansion;

  EXPECT_DOUBLE_EQ(expansion.generic_scale, 1.0);
  EXPECT_DOUBLE_EQ(expansion.generic_padding, 0.01);
  EXPECT_EQ(expansion.box_scale, (std::array<double, 3>{{1.0, 1.0, 1.0}}));
  EXPECT_EQ(expansion.box_padding, (std::array<double, 3>{{0.01, 0.01, 0.01}}));
  EXPECT_EQ(expansion.cylinder_scale, (std::array<double, 2>{{1.0, 1.0}}));
  EXPECT_EQ(expansion.cylinder_padding, (std::array<double, 2>{{0.01, 0.01}}));
}

TEST(BodyFactory, CreatesUnexpandedBodyWithoutImplicitPadding)
{
  const Sphere sphere(2.0);
  std::unique_ptr<Body> body = createBodyFromShape(sphere);
  const auto * sphere_body = dynamic_cast<const SphereBody *>(body.get());

  ASSERT_NE(sphere_body, nullptr);
  EXPECT_DOUBLE_EQ(sphere_body->getScaledRadius(), 2.0);
}

TEST(BodyFactory, AppliesGenericExpansionToSphere)
{
  const Sphere sphere(2.0);
  GeometryExpansion expansion;
  expansion.generic_scale = 1.5;
  expansion.generic_padding = 0.2;

  std::unique_ptr<Body> body = createExpandedBodyFromShape(sphere, expansion);
  const auto * sphere_body = dynamic_cast<const SphereBody *>(body.get());

  ASSERT_NE(sphere_body, nullptr);
  EXPECT_DOUBLE_EQ(sphere_body->getScaledRadius(), 3.2);
}

TEST(BodyFactory, AppliesPerAxisExpansionToBox)
{
  const BoxShape box(2.0, 4.0, 6.0);
  GeometryExpansion expansion;
  expansion.box_scale = std::array<double, 3>{{1.5, 0.5, 2.0}};
  expansion.box_padding = std::array<double, 3>{{0.1, 0.2, 0.3}};

  std::unique_ptr<Body> body = createExpandedBodyFromShape(box, expansion);
  const auto * box_body = dynamic_cast<const OrientedBoxBody *>(body.get());

  ASSERT_NE(box_body, nullptr);
  EXPECT_DOUBLE_EQ(box_body->getScaledHalfLength(), 1.6);
  EXPECT_DOUBLE_EQ(box_body->getScaledHalfWidth(), 1.2);
  EXPECT_DOUBLE_EQ(box_body->getScaledHalfHeight(), 6.3);
}

TEST(BodyFactory, AppliesRadialAndAxialExpansionToCylinder)
{
  const Cylinder cylinder(2.0, 4.0);
  GeometryExpansion expansion;
  expansion.cylinder_scale = std::array<double, 2>{{0.5, 2.0}};
  expansion.cylinder_padding = std::array<double, 2>{{0.25, 0.5}};

  std::unique_ptr<Body> body = createExpandedBodyFromShape(cylinder, expansion);
  const auto * cylinder_body = dynamic_cast<const CylinderBody *>(body.get());

  ASSERT_NE(cylinder_body, nullptr);
  EXPECT_DOUBLE_EQ(cylinder_body->getScaledRadius(), 1.25);
  EXPECT_DOUBLE_EQ(cylinder_body->getScaledHalfLength(), 4.5);
}

TEST(BodyFactory, AppliesGenericExpansionToMesh)
{
  const auto mesh = createMeshFromVertices(makeUnitCubeVertices(), makeUnitCubeTriangles());
  ASSERT_TRUE(mesh);

  GeometryExpansion expansion;
  expansion.generic_scale = 2.0;
  expansion.generic_padding = 0.25;
  std::unique_ptr<Body> body = createExpandedBodyFromShape(*mesh, expansion);
  const auto * mesh_body = dynamic_cast<const ConvexMeshBody *>(body.get());

  ASSERT_NE(mesh_body, nullptr);
  EXPECT_TRUE(mesh_body->containsPoint(tf2::Vector3(-0.74, 0.5, 0.5)));
  EXPECT_FALSE(mesh_body->containsPoint(tf2::Vector3(-0.76, 0.5, 0.5)));
  EXPECT_TRUE(mesh_body->containsPoint(tf2::Vector3(1.74, 0.5, 0.5)));
  EXPECT_FALSE(mesh_body->containsPoint(tf2::Vector3(1.76, 0.5, 0.5)));
}

TEST(BodyFactory, RejectsCollinearMeshInsteadOfReturningEmptyBody)
{
  const auto mesh = createMeshFromVertices(
    {
      tf2::Vector3(0.0, 0.0, 0.0),
      tf2::Vector3(1.0, 0.0, 0.0),
      tf2::Vector3(2.0, 0.0, 0.0),
      tf2::Vector3(3.0, 0.0, 0.0),
    },
    {0, 1, 2, 1, 2, 3});
  ASSERT_TRUE(mesh);

  const GeometryExpansion expansion = makeNeutralExpansion();
  EXPECT_THROW(createExpandedBodyFromShape(*mesh, expansion), std::runtime_error);
}

TEST(BodyFactory, NeutralExpansionMatchesUnexpandedBody)
{
  const Sphere sphere(2.0);
  const GeometryExpansion neutral = makeNeutralExpansion();
  std::unique_ptr<Body> exact_body = createBodyFromShape(sphere);
  std::unique_ptr<Body> expanded_body = createExpandedBodyFromShape(sphere, neutral);

  ASSERT_TRUE(exact_body);
  ASSERT_TRUE(expanded_body);
  BoundingSphere exact_bound;
  BoundingSphere expanded_bound;
  exact_body->computeBoundingSphere(exact_bound);
  expanded_body->computeBoundingSphere(expanded_bound);
  EXPECT_DOUBLE_EQ(expanded_bound.center.x(), exact_bound.center.x());
  EXPECT_DOUBLE_EQ(expanded_bound.center.y(), exact_bound.center.y());
  EXPECT_DOUBLE_EQ(expanded_bound.center.z(), exact_bound.center.z());
  EXPECT_DOUBLE_EQ(expanded_bound.radius, exact_bound.radius);
}

TEST(BodyFactory, ReturnsNullForUnsupportedShape)
{
  const UnknownShape shape;
  const GeometryExpansion expansion;

  EXPECT_EQ(createBodyFromShape(shape), nullptr);
  EXPECT_EQ(createExpandedBodyFromShape(shape, expansion), nullptr);
}

}  // namespace
