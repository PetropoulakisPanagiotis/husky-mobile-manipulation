#include <array>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include "hsky_self_filtering_core/model/collision_body.h"
#include "hsky_self_filtering_core/model/model_source.h"

namespace
{

bool writeUnitCubeBinaryStl(const std::string & path)
{
  struct Tri
  {
    std::array<float, 3> n;
    std::array<float, 3> a;
    std::array<float, 3> b;
    std::array<float, 3> c;
  };

  const std::array<std::array<float, 3>, 8> v{{
    {{0.f, 0.f, 0.f}},
    {{1.f, 0.f, 0.f}},
    {{1.f, 1.f, 0.f}},
    {{0.f, 1.f, 0.f}},
    {{0.f, 0.f, 1.f}},
    {{1.f, 0.f, 1.f}},
    {{1.f, 1.f, 1.f}},
    {{0.f, 1.f, 1.f}},
  }};

  const std::array<Tri, 12> tris{{
    // z = 0
    {{{0.f, 0.f, -1.f}}, v[0], v[2], v[1]},
    {{{0.f, 0.f, -1.f}}, v[0], v[3], v[2]},
    // z = 1
    {{{0.f, 0.f, 1.f}}, v[4], v[5], v[6]},
    {{{0.f, 0.f, 1.f}}, v[4], v[6], v[7]},
    // y = 0
    {{{0.f, -1.f, 0.f}}, v[0], v[1], v[5]},
    {{{0.f, -1.f, 0.f}}, v[0], v[5], v[4]},
    // y = 1
    {{{0.f, 1.f, 0.f}}, v[3], v[7], v[6]},
    {{{0.f, 1.f, 0.f}}, v[3], v[6], v[2]},
    // x = 0
    {{{-1.f, 0.f, 0.f}}, v[0], v[4], v[7]},
    {{{-1.f, 0.f, 0.f}}, v[0], v[7], v[3]},
    // x = 1
    {{{1.f, 0.f, 0.f}}, v[1], v[2], v[6]},
    {{{1.f, 0.f, 0.f}}, v[1], v[6], v[5]},
  }};

  std::ofstream out(path, std::ios::binary);
  if (!out.is_open()) {
    return false;
  }

  char header[80] = {0};
  out.write(header, sizeof(header));
  const std::uint32_t tri_count = static_cast<std::uint32_t>(tris.size());
  out.write(reinterpret_cast<const char *>(&tri_count), sizeof(tri_count));

  for (const auto & t : tris) {
    out.write(reinterpret_cast<const char *>(t.n.data()), 3 * sizeof(float));
    out.write(reinterpret_cast<const char *>(t.a.data()), 3 * sizeof(float));
    out.write(reinterpret_cast<const char *>(t.b.data()), 3 * sizeof(float));
    out.write(reinterpret_cast<const char *>(t.c.data()), 3 * sizeof(float));
    const std::uint16_t attr = 0;
    out.write(reinterpret_cast<const char *>(&attr), sizeof(attr));
  }

  return out.good();
}

std::string makeMeshUrdf(const std::string & mesh_uri, const std::string & scale)
{
  std::string urdf;
  urdf += "<robot name='mesh_scale_sanity'>\n";
  urdf += "  <link name='mesh_link'>\n";
  urdf += "    <collision>\n";
  urdf += "      <origin xyz='0 0 0' rpy='0 0 0'/>\n";
  urdf += "      <geometry>\n";
  urdf += "        <mesh filename='" + mesh_uri + "' scale='" + scale + "'/>\n";
  urdf += "      </geometry>\n";
  urdf += "    </collision>\n";
  urdf += "  </link>\n";
  urdf += "</robot>\n";
  return urdf;
}

double loadSingleBodyVolume(const std::string & urdf)
{
  robot_self_filter_geometry::GeometryExpansion geometry;
  geometry.generic_scale = 1.0;
  geometry.generic_padding = 0.0;

  const robot_self_filter_model::LinkExpansions link_expansions{{"mesh_link", geometry}};
  auto collision_bodies =
    robot_self_filter_model::buildCollisionBodiesFromLinkExpansions(
    urdf, link_expansions);
  if (collision_bodies.empty() || !collision_bodies.front().body) {
    return -1.0;
  }
  return collision_bodies.front().body->computeVolume();
}

}  // namespace

int main()
{
  const std::string stl_path = "/tmp/robot_self_filter_mesh_scale_sanity.stl";
  if (!writeUnitCubeBinaryStl(stl_path)) {
    std::fprintf(stderr, "mesh_scale_sanity: failed to write test STL: %s\n", stl_path.c_str());
    return 2;
  }

  const std::string mesh_uri = "file://" + stl_path;
  const double vol_scale_1 = loadSingleBodyVolume(makeMeshUrdf(mesh_uri, "1 1 1"));
  const double vol_scale_001 = loadSingleBodyVolume(makeMeshUrdf(mesh_uri, "0.01 0.01 0.01"));

  if (vol_scale_1 <= 0.0 || vol_scale_001 <= 0.0) {
    std::fprintf(
      stderr,
      "mesh_scale_sanity: invalid volumes. vol(1)=%g vol(0.01)=%g\n",
      vol_scale_1,
      vol_scale_001);
    return 3;
  }

  const double ratio = vol_scale_1 / vol_scale_001;
  std::printf(
    "mesh_scale_sanity: vol(scale=1)=%g vol(scale=0.01)=%g ratio=%g\n",
    vol_scale_1,
    vol_scale_001,
    ratio);

  // Expected ratio is near 1e6 for uniform 0.01 scaling.
  if (ratio < 1.0e5) {
    std::fprintf(stderr, "mesh_scale_sanity: FAILED (ratio too small)\n");
    return 4;
  }

  std::printf("mesh_scale_sanity: PASS\n");
  return 0;
}
