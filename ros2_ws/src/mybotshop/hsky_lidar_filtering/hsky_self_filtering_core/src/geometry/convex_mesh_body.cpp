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

#include "hsky_self_filtering_core/geometry/body.h"

// ConvexMeshBody implementation and its convex-hull acceleration data.

#include <LinearMath/btConvexHull.h>

#include <Eigen/LU>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace robot_self_filter_geometry
{
namespace
{

struct IntersectPoint
{
  IntersectPoint(const tf2::Vector3 &point, double time_value)
  : pt(point),
    time(time_value)
  {
  }

  tf2::Vector3 pt;
  double time;
};

struct IntersectPointOrder
{
  bool operator()(const IntersectPoint &lhs, const IntersectPoint &rhs) const
  {
    return lhs.time < rhs.time;
  }
};

constexpr double kZero = 1e-9;

bool spansThreeDimensions(const std::vector<tf2::Vector3> &vertices)
{
  if (vertices.size() < 4)
  {
    return false;
  }

  const tf2::Vector3 &origin = vertices.front();
  Eigen::MatrixXd offsets(vertices.size() - 1, 3);
  for (std::size_t i = 1; i < vertices.size(); ++i)
  {
    const tf2::Vector3 offset = vertices[i] - origin;
    if (!std::isfinite(offset.x()) || !std::isfinite(offset.y()) ||
        !std::isfinite(offset.z()))
    {
      return false;
    }
    offsets.row(i - 1) << offset.x(), offset.y(), offset.z();
  }

  return Eigen::FullPivLU<Eigen::MatrixXd>(offsets).rank() == 3;
}

inline double distanceSQR(const tf2::Vector3 &p,
                          const tf2::Vector3 &origin,
                          const tf2::Vector3 &dir)
{
  const tf2::Vector3 delta = p - origin;
  const double along = dir.dot(delta);
  return delta.length2() - along * along;
}

}  // namespace

ConvexMeshBody::ConvexMeshBody() : Body(MESH)
{
  m_radiusB = 0.0;
  m_radiusBSqr = 0.0;
  m_meshRadiusB = 0.0;
  m_meshRadiusBScaled = 0.0;
  m_scale = 1.0;
  m_padding = 0.0;
  m_cachedScale = 0.0;
  m_cachedPadding = 0.0;
  m_scaledGeometryValid = false;
  m_min.setValue(0.0, 0.0, 0.0);
  m_max.setValue(0.0, 0.0, 0.0);
  m_scaledBoxSize.setValue(0.0, 0.0, 0.0);
}

ConvexMeshBody::ConvexMeshBody(const Shape &shape) : ConvexMeshBody()
{
  setDimensions(shape);
}

bool ConvexMeshBody::containsPoint(const tf2::Vector3 &p) const
{
  if (!m_mesh_bounds_box.containsPoint(p))
  {
    return false;
  }

  tf2::Vector3 ip = m_iPose * p;
  return isPointInsidePlanes(ip);
}

double ConvexMeshBody::computeVolume() const
{
  double volume = 0.0;
  for (size_t i = 0; i < m_triangles.size() / 3; ++i)
  {
    const tf2::Vector3 &v1 = m_vertices[m_triangles[3 * i + 0]];
    const tf2::Vector3 &v2 = m_vertices[m_triangles[3 * i + 1]];
    const tf2::Vector3 &v3 = m_vertices[m_triangles[3 * i + 2]];
    volume += v1.x() * v2.y() * v3.z() + v2.x() * v3.y() * v1.z() + v3.x() * v1.y() * v2.z() -
              v1.x() * v3.y() * v2.z() - v2.x() * v1.y() * v3.z() - v3.x() * v2.y() * v1.z();
  }
  return std::fabs(volume) / 6.0;
}

void ConvexMeshBody::computeBoundingSphere(BoundingSphere &sphere) const
{
  sphere.center = m_center;
  sphere.radius = m_radiusB;
}

std::unique_ptr<Body> ConvexMeshBody::clone() const
{
  Mesh shape(m_vertices, m_triangles, {});
  auto clone = std::make_unique<ConvexMeshBody>(shape);
  clone->setScale(m_scale);
  clone->setPadding(m_padding);
  clone->setPose(m_pose);
  return clone;
}

void ConvexMeshBody::useDimensions(const Shape &shape)
{
  m_scaledGeometryValid = false;
  const auto &mesh = static_cast<const Mesh &>(shape);
  const auto &mesh_vertices = mesh.getVertices();

  if (!spansThreeDimensions(mesh_vertices))
  {
    throw std::runtime_error("Mesh vertices must span a finite 3D volume");
  }

  double maxX = -1e30;
  double maxY = -1e30;
  double maxZ = -1e30;
  double minX = 1e30;
  double minY = 1e30;
  double minZ = 1e30;

  for (const auto &vertex : mesh_vertices)
  {
    const double vx = vertex.x();
    const double vy = vertex.y();
    const double vz = vertex.z();

    if (vx > maxX) maxX = vx;
    if (vy > maxY) maxY = vy;
    if (vz > maxZ) maxZ = vz;
    if (vx < minX) minX = vx;
    if (vy < minY) minY = vy;
    if (vz < minZ) minZ = vz;
  }

  BoxShape box_shape(maxX - minX, maxY - minY, maxZ - minZ);
  m_mesh_bounds_box.setDimensions(box_shape);

  m_boxOffset.setValue((minX + maxX) / 2.0, (minY + maxY) / 2.0, (minZ + maxZ) / 2.0);
  m_min.setValue(minX, minY, minZ);
  m_max.setValue(maxX, maxY, maxZ);

  m_planes.clear();
  m_triangles.clear();
  m_vertices.clear();
  m_meshRadiusB = 0.0;
  m_meshCenter.setValue(0, 0, 0);

  std::vector<btVector3> vertices(mesh.vertexCount());
  for (std::size_t i = 0; i < mesh.vertexCount(); ++i)
  {
    const auto &vertex = mesh_vertices[i];
    vertices[i].setValue(vertex.x(), vertex.y(), vertex.z());
  }

  HullDesc hd(QF_TRIANGLES, static_cast<unsigned int>(mesh.vertexCount()), vertices.data());
  HullResult hr;
  HullLibrary hl;

  const HullError hull_error = hl.CreateConvexHull(hd, hr);
  const bool has_hull_topology =
    hull_error == QE_OK && hr.m_OutputVertices.size() >= 4 && hr.mNumFaces >= 4 &&
    hr.m_Indices.size() >= static_cast<int>(hr.mNumFaces * 3);
  if (has_hull_topology)
  {
    tf2::Vector3 sum(0, 0, 0);
    m_vertices.reserve(hr.m_OutputVertices.size());
    for (int j = 0; j < hr.m_OutputVertices.size(); ++j)
    {
      tf2::Vector3 v(hr.m_OutputVertices[j][0],
                     hr.m_OutputVertices[j][1],
                     hr.m_OutputVertices[j][2]);
      m_vertices.push_back(v);
      sum += v;
    }

    m_meshCenter = sum / static_cast<double>(hr.m_OutputVertices.size());
    for (const auto &v : m_vertices)
    {
      const double dist = v.distance2(m_meshCenter);
      if (dist > m_meshRadiusB)
      {
        m_meshRadiusB = dist;
      }
    }
    m_meshRadiusB = std::sqrt(m_meshRadiusB);

    m_triangles.reserve(hr.m_Indices.size());
    for (unsigned int j = 0; j < hr.mNumFaces; ++j)
    {
      const unsigned int i0 = hr.m_Indices[j * 3 + 0];
      const unsigned int i1 = hr.m_Indices[j * 3 + 1];
      const unsigned int i2 = hr.m_Indices[j * 3 + 2];

      tf2::Vector3 p1(hr.m_OutputVertices[i0][0], hr.m_OutputVertices[i0][1], hr.m_OutputVertices[i0][2]);
      tf2::Vector3 p2(hr.m_OutputVertices[i1][0], hr.m_OutputVertices[i1][1], hr.m_OutputVertices[i1][2]);
      tf2::Vector3 p3(hr.m_OutputVertices[i2][0], hr.m_OutputVertices[i2][1], hr.m_OutputVertices[i2][2]);

      tf2::Vector3 e1 = p2 - p1;
      e1.normalize();
      tf2::Vector3 e2 = p3 - p1;
      e2.normalize();

      tf2::Vector3 planeNormal = e1.cross(e2);
      if (planeNormal.length2() > 1e-6)
      {
        planeNormal.normalize();
        Eigen::Vector4d planeEq;
        planeEq << planeNormal.x(), planeNormal.y(), planeNormal.z(), -planeNormal.dot(p1);

        const unsigned int behindPlane = countVerticesBehindPlane(planeEq);
        if (behindPlane > 0)
        {
          Eigen::Vector4d planeEq2 = -planeEq;
          const unsigned int behindPlane2 = countVerticesBehindPlane(planeEq2);
          if (behindPlane2 < behindPlane)
          {
            planeEq = planeEq2;
          }
        }

        m_planes.push_back(planeEq);
        m_triangles.push_back(i0);
        m_triangles.push_back(i1);
        m_triangles.push_back(i2);
      }
    }
  }
  hl.ReleaseResult(hr);

  if (!has_hull_topology || m_vertices.size() < 4 || m_planes.size() < 4 ||
      m_triangles.size() < 12)
  {
    throw std::runtime_error("Failed to construct a valid 3D convex hull from mesh");
  }
}

void ConvexMeshBody::updateInternalData()
{
  if (m_scaledGeometryValid &&
      m_cachedScale == m_scale && m_cachedPadding == m_padding)
  {
    tf2::Transform pose = m_pose;
    pose.setOrigin(m_pose * m_boxOffset);
    m_mesh_bounds_box.setPose(pose);
    m_iPose = m_pose.inverse();
    m_center = m_pose * m_meshCenter;
    m_radiusB = m_meshRadiusBScaled;
    m_radiusBSqr = m_radiusB * m_radiusB;
    return;
  }

  m_scaledVertices.clear();
  m_scaledTriangles.clear();
  m_scaledPlanes.clear();

  if (m_vertices.empty() || m_triangles.empty() || m_planes.empty())
  {
    m_meshRadiusBScaled = 0.0;
    m_boxOffset.setValue(0.0, 0.0, 0.0);
    m_scaledBoxSize.setValue(0.0, 0.0, 0.0);
    BoxShape empty_box(0.0, 0.0, 0.0);
    m_mesh_bounds_box.setDimensions(empty_box);
    m_iPose = m_pose.inverse();
    m_center = m_pose.getOrigin();
    m_radiusB = 0.0;
    m_radiusBSqr = 0.0;
    m_cachedScale = m_scale;
    m_cachedPadding = m_padding;
    m_scaledGeometryValid = true;
    return;
  }

  // Uniform scale is applied about the convex-hull vertex centroid. Padding is
  // then applied as a constant outward shift of every normalized hull plane.
  // This preserves the parameter's metric meaning on both long side walls and
  // short end caps; the old bounding-radius scale made the visible clearance
  // depend on the mesh aspect ratio.
  std::vector<Eigen::Vector4d> padded_planes;
  padded_planes.reserve(m_planes.size());
  for (const auto &plane : m_planes)
  {
    const tf2::Vector3 normal(plane(0), plane(1), plane(2));
    Eigen::Vector4d padded_plane = plane;
    padded_plane(3) =
      m_scale * plane(3) - (1.0 - m_scale) * normal.dot(m_meshCenter) - m_padding;
    padded_planes.push_back(padded_plane);
  }

  // Reconstruct each padded vertex from its incident support planes. The
  // least-squares form handles triangulated coplanar faces and non-simple hull
  // vertices without the combinatorial cost of enumerating plane triples.
  // Bullet then rebuilds a clean convex triangulation for marker rendering,
  // containment and ray intersection.
  std::vector<std::vector<unsigned int>> incident_planes(m_vertices.size());
  for (std::size_t face = 0; face < m_triangles.size() / 3; ++face)
  {
    for (std::size_t corner = 0; corner < 3; ++corner)
    {
      incident_planes[m_triangles[3 * face + corner]].push_back(
        static_cast<unsigned int>(face));
    }
  }

  std::vector<tf2::Vector3> candidates;
  candidates.reserve(m_vertices.size());
  for (std::size_t vertex_index = 0; vertex_index < incident_planes.size(); ++vertex_index)
  {
    Eigen::Matrix3d normal_matrix = Eigen::Matrix3d::Zero();
    Eigen::Vector3d normal_rhs = Eigen::Vector3d::Zero();
    for (const unsigned int face_index : incident_planes[vertex_index])
    {
      const Eigen::Vector4d &plane = padded_planes[face_index];
      const Eigen::Vector3d normal(plane(0), plane(1), plane(2));
      normal_matrix += normal * normal.transpose();
      normal_rhs += normal * (-plane(3));
    }

    Eigen::FullPivLU<Eigen::Matrix3d> decomposition(normal_matrix);
    if (decomposition.rank() == 3)
    {
      const Eigen::Vector3d candidate = decomposition.solve(normal_rhs);
      candidates.emplace_back(candidate.x(), candidate.y(), candidate.z());
      continue;
    }

    const tf2::Vector3 delta = m_vertices[vertex_index] - m_meshCenter;
    const double length = delta.length();
    const double radial_scale =
      m_scale + ((length > kZero) ? m_padding / length : 0.0);
    candidates.push_back(m_meshCenter + delta * radial_scale);
  }

  // Degenerate meshes should remain queryable even if their incident-plane
  // topology cannot produce a closed padded polytope.
  if (candidates.size() < 4)
  {
    candidates.clear();
    candidates.reserve(m_vertices.size());
    for (const auto &vertex : m_vertices)
    {
      const tf2::Vector3 delta = vertex - m_meshCenter;
      const double length = delta.length();
      const double radial_scale =
        m_scale + ((length > kZero) ? m_padding / length : 0.0);
      candidates.push_back(m_meshCenter + delta * radial_scale);
    }
  }

  std::vector<btVector3> hull_input;
  hull_input.reserve(candidates.size());
  for (const auto &candidate : candidates)
  {
    hull_input.emplace_back(candidate.x(), candidate.y(), candidate.z());
  }
  HullDesc hull_description(
    QF_TRIANGLES, static_cast<unsigned int>(hull_input.size()), hull_input.data());
  HullResult hull_result;
  HullLibrary hull_library;
  if (hull_library.CreateConvexHull(hull_description, hull_result) == QE_OK)
  {
    m_scaledVertices.reserve(hull_result.m_OutputVertices.size());
    for (int index = 0; index < hull_result.m_OutputVertices.size(); ++index)
    {
      const auto &vertex = hull_result.m_OutputVertices[index];
      m_scaledVertices.emplace_back(vertex[0], vertex[1], vertex[2]);
    }
    m_scaledTriangles.reserve(hull_result.m_Indices.size());
    for (int index = 0; index < hull_result.m_Indices.size(); ++index)
    {
      m_scaledTriangles.push_back(hull_result.m_Indices[index]);
    }
    hull_library.ReleaseResult(hull_result);
  }
  else
  {
    m_scaledVertices = candidates;
    m_scaledTriangles = m_triangles;
  }

  tf2::Vector3 hull_center(0.0, 0.0, 0.0);
  for (const auto &vertex : m_scaledVertices)
  {
    hull_center += vertex;
  }
  hull_center /= static_cast<double>(m_scaledVertices.size());

  m_scaledPlanes.reserve(m_scaledTriangles.size() / 3);
  for (std::size_t face = 0; face < m_scaledTriangles.size() / 3; ++face)
  {
    const tf2::Vector3 &a = m_scaledVertices[m_scaledTriangles[3 * face + 0]];
    const tf2::Vector3 &b = m_scaledVertices[m_scaledTriangles[3 * face + 1]];
    const tf2::Vector3 &c = m_scaledVertices[m_scaledTriangles[3 * face + 2]];
    tf2::Vector3 normal = (b - a).cross(c - a);
    if (normal.length2() <= kZero)
    {
      continue;
    }
    normal.normalize();
    Eigen::Vector4d plane;
    plane << normal.x(), normal.y(), normal.z(), -normal.dot(a);
    if (normal.dot(hull_center) + plane(3) > 0.0)
    {
      plane = -plane;
    }
    m_scaledPlanes.push_back(plane);
  }

  tf2::Vector3 min_scaled(
    std::numeric_limits<double>::max(),
    std::numeric_limits<double>::max(),
    std::numeric_limits<double>::max());
  tf2::Vector3 max_scaled(
    std::numeric_limits<double>::lowest(),
    std::numeric_limits<double>::lowest(),
    std::numeric_limits<double>::lowest());
  m_meshRadiusBScaled = 0.0;
  for (const auto &vertex : m_scaledVertices)
  {
    min_scaled.setMin(vertex);
    max_scaled.setMax(vertex);
    m_meshRadiusBScaled = std::max(
      m_meshRadiusBScaled, std::sqrt(vertex.distance2(m_meshCenter)));
  }
  m_boxOffset = (min_scaled + max_scaled) * 0.5;
  m_scaledBoxSize.setValue(
    max_scaled.x() - min_scaled.x(),
    max_scaled.y() - min_scaled.y(),
    max_scaled.z() - min_scaled.z());

  BoxShape box_shape(m_scaledBoxSize.x(), m_scaledBoxSize.y(), m_scaledBoxSize.z());
  m_mesh_bounds_box.setDimensions(box_shape);

  tf2::Transform pose = m_pose;
  pose.setOrigin(m_pose * m_boxOffset);
  m_mesh_bounds_box.setPose(pose);

  m_iPose = m_pose.inverse();
  m_center = m_pose * m_meshCenter;
  m_radiusB = m_meshRadiusBScaled;
  m_radiusBSqr = m_radiusB * m_radiusB;
  m_cachedScale = m_scale;
  m_cachedPadding = m_padding;
  m_scaledGeometryValid = true;

}

bool ConvexMeshBody::intersectsRay(const tf2::Vector3 &origin,
                               const tf2::Vector3 &dir,
                               std::vector<tf2::Vector3> *intersections,
                               unsigned int count) const
{
  if (distanceSQR(m_center, origin, dir) > m_radiusBSqr)
  {
    return false;
  }
  if (!m_mesh_bounds_box.intersectsRay(origin, dir))
  {
    return false;
  }

  tf2::Vector3 local_origin = m_iPose * origin;
  const tf2::Matrix3x3 rotation(m_iPose.getBasis());
  tf2::Vector3 local_dir = rotation * dir;

  std::vector<IntersectPoint> intersections_sorted;
  bool has_hit = false;
  const unsigned int triangle_count = m_scaledTriangles.size() / 3;

  for (unsigned int i = 0; i < triangle_count; ++i)
  {
    const Eigen::Vector4d &plane = m_scaledPlanes[i];
    const double denom = plane(0) * local_dir.x() + plane(1) * local_dir.y() + plane(2) * local_dir.z();
    if (std::fabs(denom) < kZero)
    {
      continue;
    }

    const double numer =
      -(plane(0) * local_origin.x() + plane(1) * local_origin.y() + plane(2) * local_origin.z() + plane(3));
    const double t = numer / denom;
    if (t <= 0.0)
    {
      continue;
    }

    const int v1 = m_scaledTriangles[3 * i + 0];
    const int v2 = m_scaledTriangles[3 * i + 1];
    const int v3 = m_scaledTriangles[3 * i + 2];
    const tf2::Vector3 &a = m_scaledVertices[v1];
    const tf2::Vector3 &b = m_scaledVertices[v2];
    const tf2::Vector3 &c = m_scaledVertices[v3];
    const tf2::Vector3 p = local_origin + local_dir * t;

    const tf2::Vector3 cb = c - b;
    const tf2::Vector3 ab = a - b;
    const tf2::Vector3 pb = p - b;
    tf2::Vector3 c1 = cb.cross(pb);
    tf2::Vector3 c2 = cb.cross(ab);
    if (c1.dot(c2) < 0.0)
    {
      continue;
    }

    const tf2::Vector3 ca = c - a;
    const tf2::Vector3 pa = p - a;
    const tf2::Vector3 ba = -ab;
    c1 = ca.cross(pa);
    c2 = ca.cross(ba);
    if (c1.dot(c2) < 0.0)
    {
      continue;
    }

    c1 = ba.cross(pa);
    c2 = ba.cross(ca);
    if (c1.dot(c2) < 0.0)
    {
      continue;
    }

    has_hit = true;
    if (!intersections)
    {
      break;
    }
    intersections_sorted.emplace_back(origin + dir * t, t);
  }

  if (intersections && !intersections_sorted.empty())
  {
    std::sort(intersections_sorted.begin(), intersections_sorted.end(), IntersectPointOrder());
    const unsigned int n = (count > 0)
      ? std::min<unsigned int>(count, intersections_sorted.size())
      : intersections_sorted.size();
    for (unsigned int i = 0; i < n; ++i)
    {
      intersections->push_back(intersections_sorted[i].pt);
    }
  }

  return has_hit;
}

bool ConvexMeshBody::isPointInsidePlanes(const tf2::Vector3 &point) const
{
  for (const auto &plane : m_scaledPlanes)
  {
    const double dist =
      plane(0) * point.x() + plane(1) * point.y() + plane(2) * point.z() + plane(3);
    if (dist > 0.0)
    {
      return false;
    }
  }
  return true;
}

unsigned int ConvexMeshBody::countVerticesBehindPlane(const Eigen::Vector4d &planeNormal) const
{
  unsigned int result = 0;
  for (const auto &v : m_vertices)
  {
    const double dist =
      planeNormal(0) * v.x() + planeNormal(1) * v.y() + planeNormal(2) * v.z() + planeNormal(3);
    if (dist > 1e-6)
    {
      ++result;
    }
  }
  return result;
}

}  // namespace robot_self_filter_geometry
