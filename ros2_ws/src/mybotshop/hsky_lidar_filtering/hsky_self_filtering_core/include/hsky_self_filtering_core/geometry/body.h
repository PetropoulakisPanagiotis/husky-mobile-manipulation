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

#ifndef ROBOT_SELF_FILTER_GEOMETRY_BODY_H_
#define ROBOT_SELF_FILTER_GEOMETRY_BODY_H_

#include "hsky_self_filtering_core/geometry/shape.h"

#include <algorithm>
#include <cmath>
#include <Eigen/Core>
#include <limits>
#include <memory>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <vector>

namespace robot_self_filter_geometry
{

/// World-frame sphere used as a broad-phase bound for exact body checks.
struct BoundingSphere
{
  tf2::Vector3 center;
  double radius;
};

/**
 * \brief Runtime collision body created from a pose-free Shape.
 *
 * A Shape is static geometry in the collision local frame. A Body adds the
 * current pose into the query frame, plus any scaled/padded and pose-dependent
 * cache needed for fast containment, ray, and bound checks. Setters for pose,
 * scale, padding, or dimensions refresh that cache immediately.
 */
class Body
{
public:
  explicit Body(ShapeType type = UNKNOWN_SHAPE)
  {
    m_pose.setIdentity();
    m_type = type;
  }
  Body(const Body &) = delete;
  Body &operator=(const Body &) = delete;
  Body(Body &&) = delete;
  Body &operator=(Body &&) = delete;
  virtual ~Body() = default;

  const tf2::Transform &getPose() const { return m_pose; }
  /// Sets the shape-local to world transform and refreshes cached geometry.
  void setPose(const tf2::Transform &pose)
  {
    m_pose = pose;
    updateInternalData();
  }

  ShapeType getType() const { return m_type; }

  /// Replaces the underlying local-frame dimensions and refreshes cached geometry.
  void setDimensions(const Shape &shape)
  {
    useDimensions(shape);
    updateInternalData();
  }

  /// Tests a query-frame point against the current scaled/padded body.
  virtual bool containsPoint(const tf2::Vector3 &p) const = 0;
  /**
   * \brief Intersects a query-frame ray with this body.
   *
   * Callers are expected to pass a normalized direction. When intersections is
   * provided, implementations append up to count hits unless count is zero.
   */
  virtual bool intersectsRay(const tf2::Vector3 &origin,
                             const tf2::Vector3 &dir,
                             std::vector<tf2::Vector3> *intersections = nullptr,
                             unsigned int count = 0) const = 0;
  /// Tests only the finite segment [origin, origin + dir * max_distance].
  virtual bool intersectsRaySegment(const tf2::Vector3 &origin,
                                    const tf2::Vector3 &dir,
                                    double max_distance,
                                    tf2::Vector3 *first_intersection = nullptr) const
  {
    if (max_distance <= 0.0)
    {
      return false;
    }
    std::vector<tf2::Vector3> intersections;
    intersections.reserve(1);
    if (!intersectsRay(origin, dir, &intersections, 1) || intersections.empty())
    {
      return false;
    }
    const double max_distance_sq = max_distance * max_distance;
    const double hit_distance_sq = (intersections[0] - origin).length2();
    if (hit_distance_sq > max_distance_sq)
    {
      return false;
    }
    if (first_intersection)
    {
      *first_intersection = intersections[0];
    }
    return true;
  }
  /// Returns a scaled/padded volume used for ordering broad-phase checks.
  virtual double computeVolume() const = 0;
  /// Computes a query-frame bound for the current pose and dimensions.
  virtual void computeBoundingSphere(BoundingSphere &sphere) const = 0;
  virtual std::unique_ptr<Body> clone() const = 0;

protected:
  /// Copies shape-local dimensions; callers must invoke updateInternalData().
  virtual void useDimensions(const Shape &shape) = 0;
  /// Recomputes cached world-frame geometry after pose/dimension changes.
  virtual void updateInternalData() = 0;

  ShapeType m_type;
  tf2::Transform m_pose;
};

/// Runtime sphere body with uniform scale and radial padding.
///
/// Cached values store the expanded radius and posed center used by all query
/// methods; raw Shape radius is kept only as the source dimension.
class SphereBody : public Body
{
public:
  SphereBody() : Body(SPHERE)
  {
    m_scale = 1.0;
    m_padding = 0.0;
    m_radius = 0.0;
    m_radiusU = 0.0;
    m_radius2 = 0.0;
  }
  explicit SphereBody(const Shape &shape) : SphereBody() { setDimensions(shape); }

  void setScale(double s)
  {
    m_scale = s;
    updateInternalData();
  }
  void setPadding(double p)
  {
    m_padding = p;
    updateInternalData();
  }
  double getScaledRadius() const { return m_radiusU; }

  bool containsPoint(const tf2::Vector3 &p) const override;
  bool intersectsRay(const tf2::Vector3 &origin,
                     const tf2::Vector3 &dir,
                     std::vector<tf2::Vector3> *intersections = nullptr,
                     unsigned int count = 0) const override;
  bool intersectsRaySegment(const tf2::Vector3 &origin,
                            const tf2::Vector3 &dir,
                            double max_distance,
                            tf2::Vector3 *first_intersection = nullptr) const override;
  double computeVolume() const override;
  void computeBoundingSphere(BoundingSphere &sphere) const override;
  std::unique_ptr<Body> clone() const override;

protected:
  void useDimensions(const Shape &shape) override;
  void updateInternalData() override;

  double m_scale;
  double m_padding;
  double m_radius;
  double m_radiusU;
  double m_radius2;
  tf2::Vector3 m_center;
};

/// Runtime cylinder body with separate radial and axial scale/padding.
///
/// updateInternalData() converts local cylinder dimensions into expanded radius,
/// half-length, cap planes, and query-frame axis vectors.
class CylinderBody : public Body
{
public:
  CylinderBody() : Body(CYLINDER)
  {
    m_scale_rad = 1.0;
    m_scale_vert = 1.0;
    m_padding_rad = 0.0;
    m_padding_vert = 0.0;
    m_length = 0.0;
    m_length2 = 0.0;
    m_radius = 0.0;
    m_radiusU = 0.0;
    m_radius2 = 0.0;
    m_radiusB = 0.0;
    m_radiusBSqr = 0.0;
    m_d1 = 0.0;
    m_d2 = 0.0;
  }
  explicit CylinderBody(const Shape &shape) : CylinderBody() { setDimensions(shape); }

  void setScale(double scale_rad, double scale_vert)
  {
    m_scale_rad = scale_rad;
    m_scale_vert = scale_vert;
    updateInternalData();
  }
  void setPadding(double pad_rad, double pad_vert)
  {
    m_padding_rad = pad_rad;
    m_padding_vert = pad_vert;
    updateInternalData();
  }

  double getScaledRadius() const { return m_radiusU; }
  double getScaledHalfLength() const { return m_length2; }

  bool containsPoint(const tf2::Vector3 &p) const override;
  bool intersectsRay(const tf2::Vector3 &origin,
                     const tf2::Vector3 &dir,
                     std::vector<tf2::Vector3> *intersections = nullptr,
                     unsigned int count = 0) const override;
  double computeVolume() const override;
  void computeBoundingSphere(BoundingSphere &sphere) const override;
  std::unique_ptr<Body> clone() const override;

protected:
  void useDimensions(const Shape &shape) override;
  void updateInternalData() override;

  double m_scale_rad, m_scale_vert;
  double m_padding_rad, m_padding_vert;

  double m_length, m_length2, m_radius, m_radiusU, m_radius2;
  double m_radiusB, m_radiusBSqr;
  double m_d1, m_d2;

  tf2::Vector3 m_center;
  tf2::Vector3 m_normalH;
  tf2::Vector3 m_normalB1;
  tf2::Vector3 m_normalB2;
};

/// Runtime oriented box body with per-axis scale and padding.
///
/// The box cache stores expanded half-extents, world axes, corners, and a coarse
/// radius so hot-path containment/intersection can avoid rebuilding geometry.
class OrientedBoxBody : public Body
{
public:
  OrientedBoxBody() : Body(BOX)
  {
    for (int i = 0; i < 3; i++)
    {
      m_scale[i] = 1.0;
      m_padding[i] = 0.0;
    }
    m_length = m_width = m_height = 0.0;
    m_length2 = m_width2 = m_height2 = 0.0;
    m_radius2 = 0.0;
    m_radiusB = 0.0;
  }
  explicit OrientedBoxBody(const Shape &shape) : OrientedBoxBody() { setDimensions(shape); }

  void setScale(double sx, double sy, double sz)
  {
    m_scale[0] = sx;
    m_scale[1] = sy;
    m_scale[2] = sz;
    updateInternalData();
  }
  void setPadding(double px, double py, double pz)
  {
    m_padding[0] = px;
    m_padding[1] = py;
    m_padding[2] = pz;
    updateInternalData();
  }

  double getScaledHalfLength() const { return m_length2; }
  double getScaledHalfWidth() const { return m_width2; }
  double getScaledHalfHeight() const { return m_height2; }
  /// Optimized containment path used by the filter hot loop for box bodies.
  bool containsPointFast(const tf2::Vector3 &p) const
  {
    const tf2::Vector3 v = p - m_center;
    const double p_l = v.dot(m_normalL);
    if (std::fabs(p_l) > m_length2)
    {
      return false;
    }

    const double p_w = v.dot(m_normalW);
    if (std::fabs(p_w) > m_width2)
    {
      return false;
    }

    const double p_h = v.dot(m_normalH);
    return std::fabs(p_h) <= m_height2;
  }
  bool intersectsRaySegmentFast(const tf2::Vector3 &origin,
                                const tf2::Vector3 &dir,
                                double max_distance,
                                tf2::Vector3 *first_intersection = nullptr) const
  {
    constexpr double k_zero = 1e-9;

    if (max_distance <= 0.0)
    {
      return false;
    }

    const tf2::Vector3 delta = m_center - origin;
    const double along = dir.dot(delta);
    const double distance_sq = delta.length2() - along * along;
    if (distance_sq > m_radius2)
    {
      return false;
    }

    double t_near = -std::numeric_limits<double>::infinity();
    double t_far = std::numeric_limits<double>::infinity();

    for (int i = 0; i < 3; ++i)
    {
      const tf2::Vector3 &normal = (i == 0 ? m_normalL : (i == 1 ? m_normalW : m_normalH));
      const double projection = normal.dot(dir);
      const double slab_min = m_corner1.dot(normal);
      const double slab_max = m_corner2.dot(normal);

      if (std::fabs(projection) > k_zero)
      {
        double t1 = (slab_min - normal.dot(origin)) / projection;
        double t2 = (slab_max - normal.dot(origin)) / projection;
        if (t1 > t2)
        {
          std::swap(t1, t2);
        }
        if (t1 > t_near)
        {
          t_near = t1;
        }
        if (t2 < t_far)
        {
          t_far = t2;
        }
        if (t_near > t_far || t_far < 0.0)
        {
          return false;
        }
      }
      else
      {
        const double value = normal.dot(origin);
        if (value < slab_min || value > slab_max)
        {
          return false;
        }
      }
    }

    if (t_near > max_distance)
    {
      return false;
    }

    const double hit_t = (t_near > k_zero) ? t_near : t_far;
    if (hit_t < 0.0 || hit_t > max_distance)
    {
      return false;
    }

    if (first_intersection)
    {
      *first_intersection = origin + dir * hit_t;
    }
    return true;
  }

  bool containsPoint(const tf2::Vector3 &p) const override;
  bool intersectsRay(const tf2::Vector3 &origin,
                     const tf2::Vector3 &dir,
                     std::vector<tf2::Vector3> *intersections = nullptr,
                     unsigned int count = 0) const override;
  bool intersectsRaySegment(const tf2::Vector3 &origin,
                            const tf2::Vector3 &dir,
                            double max_distance,
                            tf2::Vector3 *first_intersection = nullptr) const override;
  double computeVolume() const override;
  void computeBoundingSphere(BoundingSphere &sphere) const override;
  std::unique_ptr<Body> clone() const override;

protected:
  void useDimensions(const Shape &shape) override;
  void updateInternalData() override;

  double m_scale[3];
  double m_padding[3];

  double m_length, m_width, m_height;
  double m_length2, m_width2, m_height2;
  double m_radius2, m_radiusB;

  tf2::Vector3 m_center;
  tf2::Vector3 m_normalL;
  tf2::Vector3 m_normalW;
  tf2::Vector3 m_normalH;

  tf2::Vector3 m_corner1;
  tf2::Vector3 m_corner2;
};

/**
 * \brief Convex mesh body backed by triangle planes and a bounding box.
 *
 * Mesh bodies assume the source mesh represents a convex collision shape. The
 * body keeps scaled vertices, plane equations, and a coarse bounding box in
 * cache, then applies the current query-frame pose for containment and ray
 * checks.
 */
class ConvexMeshBody : public Body
{
public:
  ConvexMeshBody();
  explicit ConvexMeshBody(const Shape &shape);
  ~ConvexMeshBody() override = default;

  void setScale(double s)
  {
    m_scale = s;
    updateInternalData();
  }
  void setPadding(double p)
  {
    m_padding = p;
    updateInternalData();
  }

  bool containsPoint(const tf2::Vector3 &p) const override;
  bool intersectsRay(const tf2::Vector3 &origin,
                     const tf2::Vector3 &dir,
                     std::vector<tf2::Vector3> *intersections = nullptr,
                     unsigned int count = 0) const override;
  double computeVolume() const override;
  void computeBoundingSphere(BoundingSphere &sphere) const override;
  std::unique_ptr<Body> clone() const override;

  const std::vector<unsigned int> &getTriangles() const { return m_scaledTriangles; }
  const std::vector<tf2::Vector3> &getScaledVertices() const { return m_scaledVertices; }

protected:
  void useDimensions(const Shape &shape) override;
  void updateInternalData() override;

  bool isPointInsidePlanes(const tf2::Vector3 &point) const;
  unsigned int countVerticesBehindPlane(const Eigen::Vector4d &planeNormal) const;

  std::vector<Eigen::Vector4d> m_planes;
  std::vector<Eigen::Vector4d> m_scaledPlanes;
  std::vector<tf2::Vector3> m_vertices;
  std::vector<tf2::Vector3> m_scaledVertices;
  std::vector<unsigned int> m_triangles;
  std::vector<unsigned int> m_scaledTriangles;
  tf2::Transform m_iPose;

  tf2::Vector3 m_center;
  tf2::Vector3 m_meshCenter;
  double m_meshRadiusB;
  double m_meshRadiusBScaled;

  tf2::Vector3 m_boxOffset;
  tf2::Vector3 m_scaledBoxSize;
  OrientedBoxBody m_mesh_bounds_box;
  double m_radiusB;
  double m_radiusBSqr;

  tf2::Vector3 m_min;
  tf2::Vector3 m_max;
  double m_scale;
  double m_padding;
  double m_cachedScale;
  double m_cachedPadding;
  bool m_scaledGeometryValid;
};

/// Produces a coarse sphere enclosing all valid input spheres.
void mergeBoundingSpheres(const std::vector<BoundingSphere> &spheres, BoundingSphere &merged_sphere);

}  // namespace robot_self_filter_geometry

#endif  // ROBOT_SELF_FILTER_GEOMETRY_BODY_H_
