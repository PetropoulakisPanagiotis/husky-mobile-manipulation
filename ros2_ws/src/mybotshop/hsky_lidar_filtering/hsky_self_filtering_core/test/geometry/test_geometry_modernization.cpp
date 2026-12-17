#include <gtest/gtest.h>

#include <algorithm>
#include <cstdlib>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <vector>

#include "hsky_self_filtering_core/geometry/body.h"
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
using robot_self_filter_geometry::Mesh;
using robot_self_filter_geometry::Sphere;
using robot_self_filter_geometry::SphereBody;
using robot_self_filter_geometry::createBodyFromShape;
using robot_self_filter_geometry::createMeshFromVertices;
using robot_self_filter_geometry::mergeBoundingSpheres;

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

std::vector<tf2::Vector3> scaleVertices(const std::vector<tf2::Vector3> &vertices,
                                        double sx,
                                        double sy,
                                        double sz)
{
  std::vector<tf2::Vector3> scaled;
  scaled.reserve(vertices.size());
  for (const auto &vertex : vertices)
  {
    scaled.emplace_back(vertex.x() * sx, vertex.y() * sy, vertex.z() * sz);
  }
  return scaled;
}

TEST(GeometryModernization, MergeBoundingSpheresResetsEmptyAndAllZeroInputs)
{
  BoundingSphere merged{tf2::Vector3(8.0, 9.0, 10.0), 11.0};
  mergeBoundingSpheres({}, merged);
  EXPECT_DOUBLE_EQ(merged.center.x(), 0.0);
  EXPECT_DOUBLE_EQ(merged.center.y(), 0.0);
  EXPECT_DOUBLE_EQ(merged.center.z(), 0.0);
  EXPECT_DOUBLE_EQ(merged.radius, 0.0);

  const std::vector<BoundingSphere> zero_spheres{
    {tf2::Vector3(1.0, 2.0, 3.0), 0.0},
    {tf2::Vector3(-4.0, -5.0, -6.0), 0.0},
  };
  merged = BoundingSphere{tf2::Vector3(8.0, 9.0, 10.0), 11.0};
  mergeBoundingSpheres(zero_spheres, merged);
  EXPECT_DOUBLE_EQ(merged.center.x(), 0.0);
  EXPECT_DOUBLE_EQ(merged.center.y(), 0.0);
  EXPECT_DOUBLE_EQ(merged.center.z(), 0.0);
  EXPECT_DOUBLE_EQ(merged.radius, 0.0);
}

TEST(GeometryModernization, MergeBoundingSpheresKeepsContainingSphere)
{
  const std::vector<BoundingSphere> spheres{
    {tf2::Vector3(0.0, 0.0, 0.0), 10.0},
    {tf2::Vector3(1.0, 0.0, 0.0), 1.0},
  };
  BoundingSphere merged;
  mergeBoundingSpheres(spheres, merged);

  EXPECT_DOUBLE_EQ(merged.center.x(), 0.0);
  EXPECT_DOUBLE_EQ(merged.center.y(), 0.0);
  EXPECT_DOUBLE_EQ(merged.center.z(), 0.0);
  EXPECT_DOUBLE_EQ(merged.radius, 10.0);
}

TEST(GeometryModernization, MergeBoundingSpheresReplacesWithContainingInput)
{
  const std::vector<BoundingSphere> spheres{
    {tf2::Vector3(1.0, 0.0, 0.0), 1.0},
    {tf2::Vector3(0.0, 0.0, 0.0), 10.0},
  };
  BoundingSphere merged;
  mergeBoundingSpheres(spheres, merged);

  EXPECT_DOUBLE_EQ(merged.center.x(), 0.0);
  EXPECT_DOUBLE_EQ(merged.center.y(), 0.0);
  EXPECT_DOUBLE_EQ(merged.center.z(), 0.0);
  EXPECT_DOUBLE_EQ(merged.radius, 10.0);
}

TEST(GeometryModernization, MergeBoundingSpheresEnclosesDisjointAndOverlappingInputs)
{
  BoundingSphere merged;
  const std::vector<BoundingSphere> disjoint{
    {tf2::Vector3(0.0, 0.0, 0.0), 1.0},
    {tf2::Vector3(4.0, 0.0, 0.0), 1.0},
  };
  mergeBoundingSpheres(disjoint, merged);
  EXPECT_NEAR(merged.center.x(), 2.0, 1e-12);
  EXPECT_NEAR(merged.center.y(), 0.0, 1e-12);
  EXPECT_NEAR(merged.center.z(), 0.0, 1e-12);
  EXPECT_NEAR(merged.radius, 3.0, 1e-12);

  const std::vector<BoundingSphere> overlapping{
    {tf2::Vector3(0.0, 0.0, 0.0), 2.0},
    {tf2::Vector3(3.0, 0.0, 0.0), 2.0},
  };
  mergeBoundingSpheres(overlapping, merged);
  EXPECT_NEAR(merged.center.x(), 1.5, 1e-12);
  EXPECT_NEAR(merged.center.y(), 0.0, 1e-12);
  EXPECT_NEAR(merged.center.z(), 0.0, 1e-12);
  EXPECT_NEAR(merged.radius, 3.5, 1e-12);
}

TEST(GeometryModernization, MeshOwnsContainerBackedData)
{
  std::vector<tf2::Vector3> vertices = {
    tf2::Vector3(0.0, 0.0, 0.0),
    tf2::Vector3(1.0, 0.0, 0.0),
    tf2::Vector3(0.0, 1.0, 0.0),
    tf2::Vector3(0.0, 0.0, 1.0),
  };
  std::vector<unsigned int> triangles = {0, 1, 2, 0, 1, 3};

  std::unique_ptr<Mesh> mesh = createMeshFromVertices(vertices, triangles);
  ASSERT_TRUE(mesh);

  vertices[0] = tf2::Vector3(99.0, 99.0, 99.0);
  triangles[0] = 3;

  EXPECT_EQ(mesh->vertexCount(), 4u);
  EXPECT_EQ(mesh->triangleCount(), 2u);
  EXPECT_EQ(mesh->getVertices().size(), 4u);
  EXPECT_EQ(mesh->getTriangles().size(), 6u);
  EXPECT_EQ(mesh->getNormals().size(), 2u);
  EXPECT_NEAR(mesh->getVertices()[0].x(), 0.0, 1e-9);
  EXPECT_EQ(mesh->getTriangles()[0], 0u);
}

TEST(GeometryModernization, CreateMeshFromVerticesComputesExpectedCounts)
{
  const std::vector<tf2::Vector3> vertices = {
    tf2::Vector3(0.0, 0.0, 0.0),
    tf2::Vector3(1.0, 0.0, 0.0),
    tf2::Vector3(1.0, 1.0, 0.0),
    tf2::Vector3(0.0, 1.0, 0.0),
  };
  const std::vector<unsigned int> triangles = {0, 1, 2, 0, 2, 3};

  std::unique_ptr<Mesh> mesh = createMeshFromVertices(vertices, triangles);
  ASSERT_TRUE(mesh);

  EXPECT_EQ(mesh->vertexCount(), 4u);
  EXPECT_EQ(mesh->triangleCount(), 2u);
  EXPECT_EQ(mesh->getVertices().size(), 4u);
  EXPECT_EQ(mesh->getTriangles().size(), 6u);
  EXPECT_EQ(mesh->getNormals().size(), 2u);
}

TEST(GeometryModernization, MeshApplyMeshScaleUpdatesVerticesAndNormalsInPlace)
{
  const std::vector<tf2::Vector3> vertices = {
    tf2::Vector3(0.0, 0.0, 0.0),
    tf2::Vector3(1.0, 0.0, 0.0),
    tf2::Vector3(0.0, 1.0, 1.0),
  };
  const std::vector<unsigned int> triangles = {0, 1, 2};

  std::unique_ptr<Mesh> mesh = createMeshFromVertices(vertices, triangles);
  ASSERT_TRUE(mesh);
  const tf2::Vector3 original_normal = mesh->getNormals()[0];

  mesh->applyMeshScale(2.0, 3.0, 4.0);

  EXPECT_EQ(mesh->vertexCount(), 3u);
  EXPECT_EQ(mesh->triangleCount(), 1u);
  EXPECT_EQ(mesh->getTriangles().size(), 3u);
  EXPECT_EQ(mesh->getTriangles()[0], 0u);
  EXPECT_EQ(mesh->getTriangles()[1], 1u);
  EXPECT_EQ(mesh->getTriangles()[2], 2u);
  EXPECT_NEAR(mesh->getVertices()[1].x(), 2.0, 1e-9);
  EXPECT_NEAR(mesh->getVertices()[1].y(), 0.0, 1e-9);
  EXPECT_NEAR(mesh->getVertices()[1].z(), 0.0, 1e-9);
  EXPECT_NEAR(mesh->getVertices()[2].x(), 0.0, 1e-9);
  EXPECT_NEAR(mesh->getVertices()[2].y(), 3.0, 1e-9);
  EXPECT_NEAR(mesh->getVertices()[2].z(), 4.0, 1e-9);

  const std::vector<tf2::Vector3> scaled_vertices = scaleVertices(vertices, 2.0, 3.0, 4.0);
  std::unique_ptr<Mesh> expected_mesh = createMeshFromVertices(scaled_vertices, triangles);
  ASSERT_TRUE(expected_mesh);

  EXPECT_NEAR(mesh->getNormals()[0].x(), expected_mesh->getNormals()[0].x(), 1e-9);
  EXPECT_NEAR(mesh->getNormals()[0].y(), expected_mesh->getNormals()[0].y(), 1e-9);
  EXPECT_NEAR(mesh->getNormals()[0].z(), expected_mesh->getNormals()[0].z(), 1e-9);
  EXPECT_TRUE(original_normal != mesh->getNormals()[0]);
}

TEST(GeometryModernization, CreateBodyFromShapeConstructsExpectedConcreteBodies)
{
  const Sphere sphere_shape(1.0);
  const Cylinder cylinder_shape(0.5, 2.0);
  const BoxShape box_shape(1.0, 2.0, 3.0);
  std::unique_ptr<Mesh> mesh_shape = createMeshFromVertices(makeUnitCubeVertices(), makeUnitCubeTriangles());
  ASSERT_TRUE(mesh_shape);

  std::unique_ptr<Body> sphere_body = createBodyFromShape(sphere_shape);
  std::unique_ptr<Body> cylinder_body = createBodyFromShape(cylinder_shape);
  std::unique_ptr<Body> box_body = createBodyFromShape(box_shape);
  std::unique_ptr<Body> mesh_body = createBodyFromShape(*mesh_shape);

  ASSERT_NE(dynamic_cast<SphereBody *>(sphere_body.get()), nullptr);
  ASSERT_NE(dynamic_cast<CylinderBody *>(cylinder_body.get()), nullptr);
  ASSERT_NE(dynamic_cast<OrientedBoxBody *>(box_body.get()), nullptr);
  ASSERT_NE(dynamic_cast<ConvexMeshBody *>(mesh_body.get()), nullptr);
}

TEST(GeometryModernization, ShapeCloneDeepCopiesAllSupportedShapes)
{
  const Sphere sphere_shape(1.5);
  const Cylinder cylinder_shape(0.5, 2.0);
  const BoxShape box_shape(1.0, 2.0, 3.0);
  std::unique_ptr<Mesh> mesh_shape = createMeshFromVertices(makeUnitCubeVertices(), makeUnitCubeTriangles());
  ASSERT_TRUE(mesh_shape);

  std::unique_ptr<robot_self_filter_geometry::Shape> sphere_clone = sphere_shape.clone();
  std::unique_ptr<robot_self_filter_geometry::Shape> cylinder_clone = cylinder_shape.clone();
  std::unique_ptr<robot_self_filter_geometry::Shape> box_clone = box_shape.clone();
  std::unique_ptr<robot_self_filter_geometry::Shape> mesh_clone = mesh_shape->clone();

  const auto *cloned_sphere = dynamic_cast<const Sphere *>(sphere_clone.get());
  const auto *cloned_cylinder = dynamic_cast<const Cylinder *>(cylinder_clone.get());
  const auto *cloned_box = dynamic_cast<const BoxShape *>(box_clone.get());
  const auto *cloned_mesh = dynamic_cast<const Mesh *>(mesh_clone.get());

  ASSERT_NE(cloned_sphere, nullptr);
  ASSERT_NE(cloned_cylinder, nullptr);
  ASSERT_NE(cloned_box, nullptr);
  ASSERT_NE(cloned_mesh, nullptr);

  EXPECT_DOUBLE_EQ(cloned_sphere->radius, 1.5);
  EXPECT_DOUBLE_EQ(cloned_cylinder->radius, 0.5);
  EXPECT_DOUBLE_EQ(cloned_cylinder->length, 2.0);
  EXPECT_DOUBLE_EQ(cloned_box->size[0], 1.0);
  EXPECT_DOUBLE_EQ(cloned_box->size[1], 2.0);
  EXPECT_DOUBLE_EQ(cloned_box->size[2], 3.0);
  EXPECT_EQ(cloned_mesh->vertexCount(), mesh_shape->vertexCount());
  EXPECT_EQ(cloned_mesh->triangleCount(), mesh_shape->triangleCount());
  EXPECT_EQ(cloned_mesh->getVertices().size(), mesh_shape->getVertices().size());
  EXPECT_EQ(cloned_mesh->getTriangles().size(), mesh_shape->getTriangles().size());
}

TEST(GeometryModernization, SphereBodySupportsSetDimensionsPoseAndQueries)
{
  Sphere sphere_shape(1.0);
  SphereBody body;
  body.setDimensions(sphere_shape);
  body.setScale(2.0);
  body.setPadding(0.5);

  tf2::Transform pose;
  pose.setIdentity();
  pose.setOrigin(tf2::Vector3(1.0, 2.0, 3.0));
  body.setPose(pose);

  BoundingSphere sphere;
  body.computeBoundingSphere(sphere);

  EXPECT_NEAR(sphere.center.x(), 1.0, 1e-9);
  EXPECT_NEAR(sphere.center.y(), 2.0, 1e-9);
  EXPECT_NEAR(sphere.center.z(), 3.0, 1e-9);
  EXPECT_NEAR(sphere.radius, 2.5, 1e-9);
  EXPECT_TRUE(body.containsPoint(tf2::Vector3(1.0, 2.0, 5.0)));
  EXPECT_FALSE(body.containsPoint(tf2::Vector3(1.0, 2.0, 5.6)));
}

TEST(GeometryModernization, ConvexMeshPaddingOffsetsEveryCubeFaceByMetricDistance)
{
  std::unique_ptr<Mesh> mesh_shape =
    createMeshFromVertices(makeUnitCubeVertices(), makeUnitCubeTriangles());
  ASSERT_TRUE(mesh_shape);
  ConvexMeshBody body(*mesh_shape);
  body.setPadding(0.2);

  EXPECT_TRUE(body.containsPoint(tf2::Vector3(-0.19, 0.5, 0.5)));
  EXPECT_FALSE(body.containsPoint(tf2::Vector3(-0.21, 0.5, 0.5)));
  EXPECT_TRUE(body.containsPoint(tf2::Vector3(1.19, 0.5, 0.5)));
  EXPECT_FALSE(body.containsPoint(tf2::Vector3(1.21, 0.5, 0.5)));
  EXPECT_TRUE(body.containsPoint(tf2::Vector3(0.5, -0.19, 0.5)));
  EXPECT_FALSE(body.containsPoint(tf2::Vector3(0.5, -0.21, 0.5)));
  EXPECT_TRUE(body.containsPoint(tf2::Vector3(0.5, 0.5, 1.19)));
  EXPECT_FALSE(body.containsPoint(tf2::Vector3(0.5, 0.5, 1.21)));

  const auto &vertices = body.getScaledVertices();
  ASSERT_FALSE(vertices.empty());
  double min_x = std::numeric_limits<double>::max();
  double max_x = std::numeric_limits<double>::lowest();
  double min_y = std::numeric_limits<double>::max();
  double max_y = std::numeric_limits<double>::lowest();
  double min_z = std::numeric_limits<double>::max();
  double max_z = std::numeric_limits<double>::lowest();
  for (const auto &vertex : vertices)
  {
    min_x = std::min(min_x, vertex.x());
    max_x = std::max(max_x, vertex.x());
    min_y = std::min(min_y, vertex.y());
    max_y = std::max(max_y, vertex.y());
    min_z = std::min(min_z, vertex.z());
    max_z = std::max(max_z, vertex.z());
  }
  EXPECT_NEAR(min_x, -0.2, 1e-6);
  EXPECT_NEAR(max_x, 1.2, 1e-6);
  EXPECT_NEAR(min_y, -0.2, 1e-6);
  EXPECT_NEAR(max_y, 1.2, 1e-6);
  EXPECT_NEAR(min_z, -0.2, 1e-6);
  EXPECT_NEAR(max_z, 1.2, 1e-6);
}

TEST(GeometryModernization, ConvexMeshScaleAndPaddingComposeAboutHullCenter)
{
  std::unique_ptr<Mesh> mesh_shape =
    createMeshFromVertices(makeUnitCubeVertices(), makeUnitCubeTriangles());
  ASSERT_TRUE(mesh_shape);
  ConvexMeshBody body(*mesh_shape);
  body.setScale(2.0);
  body.setPadding(0.1);

  EXPECT_TRUE(body.containsPoint(tf2::Vector3(-0.59, 0.5, 0.5)));
  EXPECT_FALSE(body.containsPoint(tf2::Vector3(-0.61, 0.5, 0.5)));
  EXPECT_TRUE(body.containsPoint(tf2::Vector3(0.5, 0.5, 1.59)));
  EXPECT_FALSE(body.containsPoint(tf2::Vector3(0.5, 0.5, 1.61)));
}

}  // namespace
