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

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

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

inline double distanceSQR(const tf2::Vector3 &p,
                          const tf2::Vector3 &origin,
                          const tf2::Vector3 &dir)
{
  const tf2::Vector3 delta = p - origin;
  const double along = dir.dot(delta);
  return delta.length2() - along * along;
}

}  // namespace

bool SphereBody::containsPoint(const tf2::Vector3 &p) const
{
  return (m_center - p).length2() < m_radius2;
}

void SphereBody::useDimensions(const Shape &shape)
{
  m_radius = static_cast<const Sphere &>(shape).radius;
}

void SphereBody::updateInternalData()
{
  m_radiusU = (m_radius * m_scale) + m_padding;
  m_radius2 = m_radiusU * m_radiusU;
  m_center = m_pose.getOrigin();
}

bool SphereBody::intersectsRay(const tf2::Vector3 &origin,
                           const tf2::Vector3 &dir,
                           std::vector<tf2::Vector3> *intersections,
                           unsigned int count) const
{
  if (distanceSQR(m_center, origin, dir) > m_radius2)
  {
    return false;
  }

  bool result = false;
  tf2::Vector3 cp = origin - m_center;
  const double dpcpv = cp.dot(dir);
  tf2::Vector3 w = cp - dpcpv * dir;
  const tf2::Vector3 Q = m_center + w;
  double x = m_radius2 - w.length2();

  if (std::fabs(x) < kZero)
  {
    w = Q - origin;
    const double dpQv = w.dot(dir);
    if (dpQv > kZero)
    {
      if (intersections)
      {
        intersections->push_back(Q);
      }
      result = true;
    }
  }
  else if (x > 0.0)
  {
    x = std::sqrt(x);
    w = dir * x;
    const tf2::Vector3 A = Q - w;
    const tf2::Vector3 B = Q + w;
    const double dpAv = (A - origin).dot(dir);
    const double dpBv = (B - origin).dot(dir);

    if (dpAv > kZero)
    {
      result = true;
      if (intersections)
      {
        intersections->push_back(A);
        if (count == 1)
        {
          return true;
        }
      }
    }

    if (dpBv > kZero)
    {
      result = true;
      if (intersections)
      {
        intersections->push_back(B);
      }
    }
  }

  return result;
}

bool SphereBody::intersectsRaySegment(const tf2::Vector3 &origin,
                                  const tf2::Vector3 &dir,
                                  double max_distance,
                                  tf2::Vector3 *first_intersection) const
{
  if (max_distance <= 0.0)
  {
    return false;
  }

  const tf2::Vector3 oc = origin - m_center;
  const double b = oc.dot(dir);
  const double c = oc.length2() - m_radius2;
  const double discriminant = (b * b) - c;
  if (discriminant < 0.0)
  {
    return false;
  }

  const double root = std::sqrt(std::max(0.0, discriminant));
  const double t0 = -b - root;
  const double t1 = -b + root;

  double hit_t = std::numeric_limits<double>::infinity();
  if (t0 > kZero)
  {
    hit_t = t0;
  }
  else if (t1 > kZero)
  {
    hit_t = t1;
  }

  if (!std::isfinite(hit_t) || hit_t > max_distance)
  {
    return false;
  }

  if (first_intersection)
  {
    *first_intersection = origin + dir * hit_t;
  }
  return true;
}

double SphereBody::computeVolume() const
{
  return (4.0 * M_PI * m_radiusU * m_radiusU * m_radiusU) / 3.0;
}

void SphereBody::computeBoundingSphere(BoundingSphere &sphere) const
{
  sphere.center = m_center;
  sphere.radius = m_radiusU;
}

std::unique_ptr<Body> SphereBody::clone() const
{
  Sphere shape(m_radius);
  auto clone = std::make_unique<SphereBody>(shape);
  clone->setScale(m_scale);
  clone->setPadding(m_padding);
  clone->setPose(m_pose);
  return clone;
}

bool CylinderBody::containsPoint(const tf2::Vector3 &p) const
{
  const tf2::Vector3 v = p - m_center;
  const double pH = v.dot(m_normalH);
  if (std::fabs(pH) > m_length2)
  {
    return false;
  }

  const double pB1 = v.dot(m_normalB1);
  const double remain = m_radius2 - pB1 * pB1;
  if (remain < 0.0)
  {
    return false;
  }

  const double pB2 = v.dot(m_normalB2);
  return (pB2 * pB2 < remain);
}

void CylinderBody::useDimensions(const Shape &shape)
{
  const auto &cylinder = static_cast<const Cylinder &>(shape);
  m_length = cylinder.length;
  m_radius = cylinder.radius;
}

void CylinderBody::updateInternalData()
{
  m_radiusU = (m_radius * m_scale_rad) + m_padding_rad;
  m_radius2 = m_radiusU * m_radiusU;
  m_length2 = ((m_length * 0.5) * m_scale_vert) + m_padding_vert;
  m_center = m_pose.getOrigin();

  m_radiusBSqr = m_length2 * m_length2 + m_radius2;
  m_radiusB = std::sqrt(m_radiusBSqr);

  tf2::Matrix3x3 basis(m_pose.getBasis());
  m_normalB1 = basis.getColumn(0);
  m_normalB2 = basis.getColumn(1);
  m_normalH = basis.getColumn(2);

  const double tmp = -m_normalH.dot(m_center);
  m_d1 = tmp + m_length2;
  m_d2 = tmp - m_length2;
}

bool CylinderBody::intersectsRay(const tf2::Vector3 &origin,
                             const tf2::Vector3 &dir,
                             std::vector<tf2::Vector3> *intersections,
                             unsigned int count) const
{
  if (distanceSQR(m_center, origin, dir) > m_radiusBSqr)
  {
    return false;
  }

  std::vector<IntersectPoint> ipts;

  const double tmp = m_normalH.dot(dir);
  if (std::fabs(tmp) > kZero)
  {
    const double tmp2 = -m_normalH.dot(origin);

    const double t1 = (tmp2 - m_d1) / tmp;
    if (t1 > 0.0)
    {
      const tf2::Vector3 p1 = origin + dir * t1;
      tf2::Vector3 v1 = p1 - m_center;
      v1 = v1 - m_normalH.dot(v1) * m_normalH;
      if (v1.length2() < (m_radius2 + kZero))
      {
        if (!intersections)
        {
          return true;
        }
        ipts.emplace_back(p1, t1);
      }
    }

    const double t2 = (tmp2 - m_d2) / tmp;
    if (t2 > 0.0)
    {
      const tf2::Vector3 p2 = origin + dir * t2;
      tf2::Vector3 v2 = p2 - m_center;
      v2 = v2 - m_normalH.dot(v2) * m_normalH;
      if (v2.length2() < (m_radius2 + kZero))
      {
        if (!intersections)
        {
          return true;
        }
        ipts.emplace_back(p2, t2);
      }
    }
  }

  if (ipts.size() < 2)
  {
    const tf2::Vector3 VD = m_normalH.cross(dir);
    const tf2::Vector3 ROD = m_normalH.cross(origin - m_center);
    const double a = VD.length2();
    const double b = 2.0 * ROD.dot(VD);
    const double c = ROD.length2() - m_radius2;
    double d = b * b - 4.0 * a * c;

    if ((d > 0.0) && (std::fabs(a) > kZero))
    {
      d = std::sqrt(d);
      const double e = 2.0 * a;
      const double t1 = (-b + d) / e;
      const double t2 = (-b - d) / e;

      if (t1 > 0.0)
      {
        const tf2::Vector3 p1 = origin + dir * t1;
        const tf2::Vector3 v1 = m_center - p1;
        if (std::fabs(m_normalH.dot(v1)) < (m_length2 + kZero))
        {
          if (!intersections)
          {
            return true;
          }
          ipts.emplace_back(p1, t1);
        }
      }

      if (t2 > 0.0)
      {
        const tf2::Vector3 p2 = origin + dir * t2;
        const tf2::Vector3 v2 = m_center - p2;
        if (std::fabs(m_normalH.dot(v2)) < (m_length2 + kZero))
        {
          if (!intersections)
          {
            return true;
          }
          ipts.emplace_back(p2, t2);
        }
      }
    }
  }

  if (ipts.empty())
  {
    return false;
  }

  std::sort(ipts.begin(), ipts.end(), IntersectPointOrder());
  const unsigned int n = (count > 0) ? std::min<unsigned int>(count, ipts.size()) : ipts.size();
  for (unsigned int i = 0; i < n; ++i)
  {
    intersections->push_back(ipts[i].pt);
  }
  return true;
}

double CylinderBody::computeVolume() const
{
  return M_PI * m_radius2 * (m_length2 * 2.0);
}

void CylinderBody::computeBoundingSphere(BoundingSphere &sphere) const
{
  sphere.center = m_center;
  sphere.radius = m_radiusB;
}

std::unique_ptr<Body> CylinderBody::clone() const
{
  Cylinder shape(m_radius, m_length);
  auto clone = std::make_unique<CylinderBody>(shape);
  clone->setScale(m_scale_rad, m_scale_vert);
  clone->setPadding(m_padding_rad, m_padding_vert);
  clone->setPose(m_pose);
  return clone;
}

bool OrientedBoxBody::containsPoint(const tf2::Vector3 &p) const
{
  const tf2::Vector3 v = p - m_center;
  const double pL = v.dot(m_normalL);
  if (std::fabs(pL) > m_length2)
  {
    return false;
  }

  const double pW = v.dot(m_normalW);
  if (std::fabs(pW) > m_width2)
  {
    return false;
  }

  const double pH = v.dot(m_normalH);
  if (std::fabs(pH) > m_height2)
  {
    return false;
  }

  return true;
}

void OrientedBoxBody::useDimensions(const Shape &shape)
{
  const double *size = static_cast<const BoxShape &>(shape).size;
  m_length = size[0];
  m_width = size[1];
  m_height = size[2];
}

void OrientedBoxBody::updateInternalData()
{
  const double halfL = 0.5 * m_length * m_scale[0] + m_padding[0];
  const double halfW = 0.5 * m_width * m_scale[1] + m_padding[1];
  const double halfH = 0.5 * m_height * m_scale[2] + m_padding[2];

  m_length2 = halfL;
  m_width2 = halfW;
  m_height2 = halfH;

  m_center = m_pose.getOrigin();
  m_radius2 = (halfL * halfL) + (halfW * halfW) + (halfH * halfH);
  m_radiusB = std::sqrt(m_radius2);

  tf2::Matrix3x3 basis(m_pose.getBasis());
  m_normalL = basis.getColumn(0);
  m_normalW = basis.getColumn(1);
  m_normalH = basis.getColumn(2);

  const tf2::Vector3 tmp = m_normalL * halfL + m_normalW * halfW + m_normalH * halfH;
  m_corner1 = m_center - tmp;
  m_corner2 = m_center + tmp;
}

bool OrientedBoxBody::intersectsRay(const tf2::Vector3 &origin,
                        const tf2::Vector3 &dir,
                        std::vector<tf2::Vector3> *intersections,
                        unsigned int count) const
{
  if (distanceSQR(m_center, origin, dir) > m_radius2)
  {
    return false;
  }

  double t_near = -std::numeric_limits<double>::infinity();
  double t_far = std::numeric_limits<double>::infinity();

  for (int i = 0; i < 3; ++i)
  {
    const tf2::Vector3 &normal = (i == 0 ? m_normalL : (i == 1 ? m_normalW : m_normalH));
    const double dp = normal.dot(dir);
    const double c1 = m_corner1.dot(normal);
    const double c2 = m_corner2.dot(normal);

    if (std::fabs(dp) > kZero)
    {
      double t1 = (c1 - normal.dot(origin)) / dp;
      double t2 = (c2 - normal.dot(origin)) / dp;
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
      if ((value < c1) || (value > c2))
      {
        return false;
      }
    }
  }

  if (intersections)
  {
    if ((t_far - t_near) > kZero)
    {
      intersections->push_back(origin + dir * t_near);
      if (count > 1)
      {
        intersections->push_back(origin + dir * t_far);
      }
    }
    else
    {
      intersections->push_back(origin + dir * t_far);
    }
  }

  return true;
}

bool OrientedBoxBody::intersectsRaySegment(const tf2::Vector3 &origin,
                               const tf2::Vector3 &dir,
                               double max_distance,
                               tf2::Vector3 *first_intersection) const
{
  if (max_distance <= 0.0)
  {
    return false;
  }
  if (distanceSQR(m_center, origin, dir) > m_radius2)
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

    if (std::fabs(projection) > kZero)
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

  const double hit_t = (t_near > kZero) ? t_near : t_far;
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

double OrientedBoxBody::computeVolume() const
{
  return 8.0 * m_length2 * m_width2 * m_height2;
}

void OrientedBoxBody::computeBoundingSphere(BoundingSphere &sphere) const
{
  sphere.center = m_center;
  sphere.radius = m_radiusB;
}

std::unique_ptr<Body> OrientedBoxBody::clone() const
{
  BoxShape shape(m_length, m_width, m_height);
  auto clone = std::make_unique<OrientedBoxBody>(shape);
  clone->setScale(m_scale[0], m_scale[1], m_scale[2]);
  clone->setPadding(m_padding[0], m_padding[1], m_padding[2]);
  clone->setPose(m_pose);
  return clone;
}

void mergeBoundingSpheres(
  const std::vector<BoundingSphere> & spheres,
  BoundingSphere & merged_sphere)
{
  if (spheres.empty()) {
    merged_sphere.center.setValue(0.0, 0.0, 0.0);
    merged_sphere.radius = 0.0;
    return;
  }

  constexpr double kEps = 1e-12;
  bool initialized = false;
  for (const auto & sphere : spheres) {
    if (sphere.radius <= 0.0) {
      continue;
    }

    if (!initialized) {
      merged_sphere = sphere;
      initialized = true;
      continue;
    }

    const tf2::Vector3 diff = sphere.center - merged_sphere.center;
    const double dist = diff.length();
    const double merged_radius = merged_sphere.radius;
    const double sphere_radius = sphere.radius;

    if (dist + merged_radius <= sphere_radius) {
      merged_sphere = sphere;
      continue;
    }
    if (dist + sphere_radius <= merged_radius) {
      continue;
    }

    const double new_radius = (dist + merged_radius + sphere_radius) * 0.5;
    if (dist > kEps) {
      const double shift = (new_radius - merged_radius) / dist;
      merged_sphere.center += diff * shift;
    }
    merged_sphere.radius = new_radius;
  }

  if (!initialized) {
    merged_sphere.center.setValue(0.0, 0.0, 0.0);
    merged_sphere.radius = 0.0;
  }
}

}  // namespace robot_self_filter_geometry
