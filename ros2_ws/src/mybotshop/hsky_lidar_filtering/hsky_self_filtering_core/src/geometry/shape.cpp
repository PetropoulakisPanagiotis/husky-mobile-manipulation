/*
 * Copyright (c) 2008, Willow Garage, Inc.
 * Copyright (c) 2026, JunChen
 * All rights reserved.
 * Modified by JunChen for the robot_self_filter_stack modular refactor.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the Willow Garage, Inc. nor the names of its
 *       contributors may be used to endorse or promote products derived from
 *       this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include "hsky_self_filtering_core/geometry/shape.h"

#include <algorithm>
#include <set>
#include <utility>
#include <vector>

#include <tf2/LinearMath/Vector3.h>

namespace robot_self_filter_geometry
{
namespace
{

struct VertexWithIndex
{
  tf2::Vector3 point;
  unsigned int index{0};
};

struct VertexByValue
{
  bool operator()(const VertexWithIndex &lhs, const VertexWithIndex &rhs) const
  {
    if (lhs.point.x() < rhs.point.x()) return true;
    if (lhs.point.x() > rhs.point.x()) return false;
    if (lhs.point.y() < rhs.point.y()) return true;
    if (lhs.point.y() > rhs.point.y()) return false;
    if (lhs.point.z() < rhs.point.z()) return true;
    return false;
  }
};

struct VertexByIndex
{
  bool operator()(const VertexWithIndex &lhs, const VertexWithIndex &rhs) const
  {
    return lhs.index < rhs.index;
  }
};

std::vector<tf2::Vector3> computeTriangleNormals(
  const std::vector<tf2::Vector3> &vertices,
  const std::vector<unsigned int> &triangles)
{
  // Mesh construction keeps one normal per triangle and assumes indices already
  // reference valid vertices grouped in triples.
  const std::size_t triangle_count = triangles.size() / 3;
  std::vector<tf2::Vector3> normals;
  normals.reserve(triangle_count);
  for (std::size_t i = 0; i < triangle_count; ++i)
  {
    const tf2::Vector3 s1 = vertices[triangles[3 * i]] - vertices[triangles[3 * i + 1]];
    const tf2::Vector3 s2 = vertices[triangles[3 * i + 1]] - vertices[triangles[3 * i + 2]];
    tf2::Vector3 normal = s1.cross(s2);
    normal.normalize();
    normals.push_back(normal);
  }
  return normals;
}

}  // namespace

void Mesh::applyMeshScale(double sx, double sy, double sz)
{
  // Per-axis scaling changes the geometry, so normals must be rebuilt.
  for (auto &vertex : vertices_)
  {
    vertex = tf2::Vector3(vertex.x() * sx, vertex.y() * sy, vertex.z() * sz);
  }
  normals_ = computeTriangleNormals(vertices_, triangles_);
}

std::unique_ptr<Mesh> createMeshFromVertices(const std::vector<tf2::Vector3> &vertices,
                                             const std::vector<unsigned int> &triangles)
{
  // This overload trusts explicit triangle indices and only derives normals.
  return std::make_unique<Mesh>(vertices, triangles, computeTriangleNormals(vertices, triangles));
}

std::unique_ptr<Mesh> createMeshFromVertices(const std::vector<tf2::Vector3> &source)
{
  if (source.size() < 3)
  {
    return nullptr;
  }

  std::set<VertexWithIndex, VertexByValue> unique_vertices;
  std::vector<unsigned int> triangles;

  // The flat source vector is triangle soup: every three vertices define one
  // face, and exact duplicate vertices are collapsed for compact storage.
  for (size_t i = 0; i < source.size() / 3; ++i)
  {
    VertexWithIndex vt;

    vt.point = source[3 * i];
    auto p1 = unique_vertices.find(vt);
    if (p1 == unique_vertices.end())
    {
      vt.index = unique_vertices.size();
      unique_vertices.insert(vt);
    }
    else
    {
      vt.index = p1->index;
    }
    triangles.push_back(vt.index);

    vt.point = source[3 * i + 1];
    auto p2 = unique_vertices.find(vt);
    if (p2 == unique_vertices.end())
    {
      vt.index = unique_vertices.size();
      unique_vertices.insert(vt);
    }
    else
    {
      vt.index = p2->index;
    }
    triangles.push_back(vt.index);

    vt.point = source[3 * i + 2];
    auto p3 = unique_vertices.find(vt);
    if (p3 == unique_vertices.end())
    {
      vt.index = unique_vertices.size();
      unique_vertices.insert(vt);
    }
    else
    {
      vt.index = p3->index;
    }
    triangles.push_back(vt.index);
  }

  std::vector<VertexWithIndex> vertices_by_index;
  vertices_by_index.insert(vertices_by_index.begin(), unique_vertices.begin(), unique_vertices.end());
  std::sort(vertices_by_index.begin(), vertices_by_index.end(), VertexByIndex());

  std::vector<tf2::Vector3> vertices;
  vertices.reserve(vertices_by_index.size());
  for (const auto &vertex_with_index : vertices_by_index)
  {
    vertices.push_back(vertex_with_index.point);
  }

  std::vector<tf2::Vector3> normals = computeTriangleNormals(vertices, triangles);
  return std::make_unique<Mesh>(std::move(vertices), std::move(triangles), std::move(normals));
}

}  // namespace robot_self_filter_geometry
