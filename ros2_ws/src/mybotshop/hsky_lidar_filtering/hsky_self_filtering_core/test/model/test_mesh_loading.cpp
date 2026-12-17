// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#include <gtest/gtest.h>

#include <boost/filesystem.hpp>

#include <algorithm>
#include <array>
#include <cstdint>
#include <fstream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "hsky_self_filtering_core/geometry/body.h"
#include "hsky_self_filtering_core/geometry/geometry_expansion.h"
#include "hsky_self_filtering_core/model/collision_body.h"
#include "hsky_self_filtering_core/model/visual_ray_model.h"

namespace
{

class TemporaryMeshFile
{
public:
  explicit TemporaryMeshFile(const std::string & extension)
  : path_(boost::filesystem::temp_directory_path() /
      boost::filesystem::unique_path("hsky-self-filter-%%%%-%%%%" + extension))
  {
  }

  ~TemporaryMeshFile()
  {
    boost::system::error_code error;
    boost::filesystem::remove(path_, error);
  }

  const boost::filesystem::path & path() const {return path_;}
  std::string uri() const {return "file://" + path_.string();}

private:
  boost::filesystem::path path_;
};

std::string makeMeshUrdf(const std::string & uri, const std::string & scale)
{
  return
    "<robot name='mesh_test'>"
    "  <link name='mesh_link'>"
    "    <collision>"
    "      <geometry><mesh filename='" + uri + "' scale='" + scale + "'/></geometry>"
    "    </collision>"
    "  </link>"
    "</robot>";
}

robot_self_filter_model::CollisionBodies loadMeshBody(
  const std::string & uri,
  const std::string & scale)
{
  robot_self_filter_geometry::GeometryExpansion exact_expansion;
  exact_expansion.generic_padding = 0.0;
  return robot_self_filter_model::buildCollisionBodiesFromLinkExpansions(
    makeMeshUrdf(uri, scale),
    {{"mesh_link", exact_expansion}});
}

const robot_self_filter_geometry::ConvexMeshBody & requireSingleMeshBody(
  const robot_self_filter_model::CollisionBodies & collision_bodies)
{
  EXPECT_EQ(collision_bodies.size(), 1U);
  const auto * mesh_body = collision_bodies.empty() ? nullptr :
    dynamic_cast<const robot_self_filter_geometry::ConvexMeshBody *>(
    collision_bodies.front().body.get());
  EXPECT_NE(mesh_body, nullptr);
  if (!mesh_body) {
    throw std::runtime_error("Expected one convex mesh collision body");
  }
  EXPECT_EQ(mesh_body->getPose(), tf2::Transform::getIdentity());
  return *mesh_body;
}

std::array<double, 6> meshBounds(const robot_self_filter_geometry::ConvexMeshBody & mesh_body)
{
  std::array<double, 6> bounds{{
    std::numeric_limits<double>::max(),
    std::numeric_limits<double>::lowest(),
    std::numeric_limits<double>::max(),
    std::numeric_limits<double>::lowest(),
    std::numeric_limits<double>::max(),
    std::numeric_limits<double>::lowest()}};
  for (const auto & vertex : mesh_body.getScaledVertices()) {
    bounds[0] = std::min(bounds[0], vertex.x());
    bounds[1] = std::max(bounds[1], vertex.x());
    bounds[2] = std::min(bounds[2], vertex.y());
    bounds[3] = std::max(bounds[3], vertex.y());
    bounds[4] = std::min(bounds[4], vertex.z());
    bounds[5] = std::max(bounds[5], vertex.z());
  }
  return bounds;
}

void writeBinaryTetrahedronStl(const boost::filesystem::path & path)
{
  std::ofstream output(path.string(), std::ios::binary);
  ASSERT_TRUE(output.is_open());

  const std::array<char, 80> header{};
  const std::uint32_t triangle_count = 4U;
  const std::array<float, 3> normal{{0.0F, 0.0F, 1.0F}};
  const std::array<std::array<float, 9>, 4> triangles{{
    {{0.0F, 0.0F, 0.0F, 0.0F, 3.0F, 0.0F, 2.0F, 0.0F, 0.0F}},
    {{0.0F, 0.0F, 0.0F, 2.0F, 0.0F, 0.0F, 0.0F, 0.0F, 4.0F}},
    {{0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 4.0F, 0.0F, 3.0F, 0.0F}},
    {{2.0F, 0.0F, 0.0F, 0.0F, 3.0F, 0.0F, 0.0F, 0.0F, 4.0F}}
  }};
  const std::uint16_t attributes = 0U;

  output.write(header.data(), header.size());
  output.write(reinterpret_cast<const char *>(&triangle_count), sizeof(triangle_count));
  for (const auto & vertices : triangles) {
    output.write(reinterpret_cast<const char *>(normal.data()), sizeof(normal));
    output.write(reinterpret_cast<const char *>(vertices.data()), sizeof(vertices));
    output.write(reinterpret_cast<const char *>(&attributes), sizeof(attributes));
  }
  ASSERT_TRUE(output.good());
}

void writeText(const boost::filesystem::path & path, const std::string & text)
{
  std::ofstream output(path.string(), std::ios::binary);
  ASSERT_TRUE(output.is_open());
  output.write(text.data(), static_cast<std::streamsize>(text.size()));
  ASSERT_TRUE(output.good());
}

std::string makeIndexedTetrahedronDae(
  const std::string & unit_meter,
  const std::string & visual_scene_nodes)
{
  return
    R"(<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset><unit name="model_unit" meter=")" + unit_meter +
    R"("/><up_axis>Z_UP</up_axis></asset>
  <library_geometries>
    <geometry id="tetrahedron" name="tetrahedron"><mesh>
      <source id="tetrahedron-positions">
        <float_array id="tetrahedron-positions-array" count="12">0 0 0 1 0 0 0 1 0 0 0 1</float_array>
        <technique_common><accessor source="#tetrahedron-positions-array" count="4" stride="3">
          <param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>
        </accessor></technique_common>
      </source>
      <vertices id="tetrahedron-vertices"><input semantic="POSITION" source="#tetrahedron-positions"/></vertices>
      <triangles count="4"><input semantic="VERTEX" source="#tetrahedron-vertices" offset="0"/><p>0 2 1 0 1 3 0 3 2 1 2 3</p></triangles>
    </mesh></geometry>
  </library_geometries>
  <library_visual_scenes><visual_scene id="Scene">)" + visual_scene_nodes +
    R"(</visual_scene></library_visual_scenes>
  <scene><instance_visual_scene url="#Scene"/></scene>
</COLLADA>)";
}

TEST(ModelMeshLoading, RayQueryKeepsGapsBetweenMeshComponentsAndAppliesScale)
{
  TemporaryMeshFile resource(".dae");
  writeText(resource.path(), makeIndexedTetrahedronDae("1.0",
    R"(<node id="one"><instance_geometry url="#tetrahedron"/></node>
       <node id="two"><translate>4 0 0</translate><instance_geometry url="#tetrahedron"/></node>)"));

  robot_self_filter_model::UrdfModelSource source;
  source.auto_discover_collision_links = false;
  source.include_links = {"mesh_link"};
  source.robot_description = "<robot name='test'><link name='mesh_link'>"
    "<visual><origin xyz='0 0 1'/><geometry><mesh filename='" + resource.uri() +
    "' scale='2 1 0.5'/></geometry></visual></link></robot>";
  const auto model = robot_self_filter_model::buildVisualRayModel(source);
  const tf2::Vector3 up(0, 0, 1);
  // The two disjoint tetrahedra leave open space inside their common convex hull.
  EXPECT_TRUE(std::isinf(model->firstHit(tf2::Vector3(4, 0.25, 0), up, 0, 2)));
  for (double x : {0.5, 8.5}) {
    const tf2::Vector3 from(x, 0.25, 0);
    EXPECT_NEAR(model->firstHit(from, up, 0.30, 2), 1.0, 1e-6);
    EXPECT_NEAR(model->firstHit(from, up, 1.10, 2), 1.25, 1e-6);
    EXPECT_TRUE(std::isinf(model->firstHit(from, up, 1.26, 2)));
  }
}

TEST(ModelMeshLoading, LoadsBinaryStlAndAppliesUrdfScale)
{
  TemporaryMeshFile resource(".stl");
  writeBinaryTetrahedronStl(resource.path());

  const auto collision_bodies = loadMeshBody(resource.uri(), "0.5 0.25 1.0");
  const auto & mesh_body = requireSingleMeshBody(collision_bodies);
  ASSERT_EQ(mesh_body.getScaledVertices().size(), 4U);
  ASSERT_EQ(mesh_body.getTriangles().size() / 3U, 4U);
  const auto bounds = meshBounds(mesh_body);
  EXPECT_DOUBLE_EQ(bounds[0], 0.0);
  EXPECT_DOUBLE_EQ(bounds[1], 1.0);
  EXPECT_DOUBLE_EQ(bounds[2], 0.0);
  EXPECT_DOUBLE_EQ(bounds[3], 0.75);
  EXPECT_DOUBLE_EQ(bounds[4], 0.0);
  EXPECT_DOUBLE_EQ(bounds[5], 4.0);
}

TEST(ModelMeshLoading, LoadsDaeUnitMetadataAndAppliesUrdfScale)
{
  TemporaryMeshFile resource(".dae");
  writeText(
    resource.path(),
    R"(<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset><unit name="centimeter" meter="0.01"/><up_axis>Z_UP</up_axis></asset>
  <library_geometries>
    <geometry id="tetrahedron" name="tetrahedron"><mesh>
      <source id="tetrahedron-positions">
        <float_array id="tetrahedron-positions-array" count="12">0 0 0 100 0 0 0 200 0 0 0 300</float_array>
        <technique_common><accessor source="#tetrahedron-positions-array" count="4" stride="3">
          <param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>
        </accessor></technique_common>
      </source>
      <vertices id="tetrahedron-vertices"><input semantic="POSITION" source="#tetrahedron-positions"/></vertices>
      <triangles count="4"><input semantic="VERTEX" source="#tetrahedron-vertices" offset="0"/><p>0 2 1 0 1 3 0 3 2 1 2 3</p></triangles>
    </mesh></geometry>
  </library_geometries>
  <library_visual_scenes>
    <visual_scene id="Scene"><node id="tetrahedron-node"><instance_geometry url="#tetrahedron"/></node></visual_scene>
  </library_visual_scenes>
  <scene><instance_visual_scene url="#Scene"/></scene>
</COLLADA>)");

  const auto collision_bodies = loadMeshBody(resource.uri(), "2.0 3.0 1.0");
  const auto & mesh_body = requireSingleMeshBody(collision_bodies);
  ASSERT_EQ(mesh_body.getScaledVertices().size(), 4U);
  ASSERT_EQ(mesh_body.getTriangles().size() / 3U, 4U);
  const auto bounds = meshBounds(mesh_body);
  EXPECT_NEAR(bounds[0], 0.0, 1e-9);
  EXPECT_NEAR(bounds[1], 2.0, 1e-6);
  EXPECT_NEAR(bounds[2], 0.0, 1e-9);
  EXPECT_NEAR(bounds[3], 6.0, 1e-6);
  EXPECT_NEAR(bounds[4], 0.0, 1e-9);
  EXPECT_NEAR(bounds[5], 3.0, 1e-6);
}

TEST(ModelMeshLoading, LoadsIndexedDaeFacesWithoutDiscardingSharedVertices)
{
  TemporaryMeshFile resource(".dae");
  writeText(
    resource.path(),
    makeIndexedTetrahedronDae(
      "1.0",
      R"(<node id="tetrahedron-node"><instance_geometry url="#tetrahedron"/></node>)"));

  const auto collision_bodies = loadMeshBody(resource.uri(), "1 1 1");
  const auto & mesh_body = requireSingleMeshBody(collision_bodies);
  EXPECT_EQ(mesh_body.getScaledVertices().size(), 4U);
  EXPECT_EQ(mesh_body.getTriangles().size() / 3U, 4U);
  const auto bounds = meshBounds(mesh_body);
  EXPECT_NEAR(bounds[0], 0.0, 1e-9);
  EXPECT_NEAR(bounds[1], 1.0, 1e-9);
  EXPECT_NEAR(bounds[2], 0.0, 1e-9);
  EXPECT_NEAR(bounds[3], 1.0, 1e-9);
  EXPECT_NEAR(bounds[4], 0.0, 1e-9);
  EXPECT_NEAR(bounds[5], 1.0, 1e-9);
}

TEST(ModelMeshLoading, AppliesCompleteRootToChildDaeNodeTransform)
{
  TemporaryMeshFile resource(".dae");
  writeText(
    resource.path(),
    makeIndexedTetrahedronDae(
      "1.0",
      R"(<node id="root-node">
        <translate>10 20 30</translate>
        <node id="child-node">
          <translate>1 2 3</translate>
          <instance_geometry url="#tetrahedron"/>
        </node>
      </node>)"));

  const auto collision_bodies = loadMeshBody(resource.uri(), "1 1 1");
  const auto & mesh_body = requireSingleMeshBody(collision_bodies);
  ASSERT_EQ(mesh_body.getTriangles().size() / 3U, 4U);
  const auto bounds = meshBounds(mesh_body);
  EXPECT_NEAR(bounds[0], 11.0, 1e-6);
  EXPECT_NEAR(bounds[1], 12.0, 1e-6);
  EXPECT_NEAR(bounds[2], 22.0, 1e-6);
  EXPECT_NEAR(bounds[3], 23.0, 1e-6);
  EXPECT_NEAR(bounds[4], 33.0, 1e-6);
  EXPECT_NEAR(bounds[5], 34.0, 1e-6);
}

TEST(ModelMeshLoading, RejectsNonPositiveAndNonFiniteColladaUnits)
{
  const std::vector<std::string> invalid_units{"0", "-1", "nan"};
  for (const auto & unit : invalid_units) {
    SCOPED_TRACE("unit=" + unit);
    TemporaryMeshFile resource(".dae");
    writeText(
      resource.path(),
      makeIndexedTetrahedronDae(
        unit,
        R"(<node id="tetrahedron-node"><instance_geometry url="#tetrahedron"/></node>)"));
    EXPECT_THROW(
      loadMeshBody(resource.uri(), "1 1 1"),
      std::runtime_error);
  }
}

TEST(ModelMeshLoading, RejectsShortAndTruncatedBinaryStl)
{
  TemporaryMeshFile short_resource(".stl");
  writeText(short_resource.path(), "too short");
  EXPECT_THROW(
    loadMeshBody(short_resource.uri(), "1 1 1"),
    std::runtime_error);

  TemporaryMeshFile truncated_resource(".stl");
  std::ofstream output(truncated_resource.path().string(), std::ios::binary);
  ASSERT_TRUE(output.is_open());
  const std::array<char, 80> header{};
  const std::uint32_t triangle_count = 1U;
  output.write(header.data(), header.size());
  output.write(reinterpret_cast<const char *>(&triangle_count), sizeof(triangle_count));
  output.close();
  EXPECT_THROW(
    loadMeshBody(truncated_resource.uri(), "1 1 1"),
    std::runtime_error);
}

}  // namespace
