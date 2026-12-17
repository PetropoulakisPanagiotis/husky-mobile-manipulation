/*********************************************************************
* Software License Agreement (BSD License)
*
*  Copyright (c) 2008, Willow Garage, Inc.
*  Copyright (c) 2026, JunChen
*  All rights reserved.
*  Modifications: major modular refactor and API redesign for
*  robot_self_filter_stack.
*
*  Redistribution and use in source and binary forms, with or without
*  modification, are permitted provided that the following conditions
*  are met:
*
*   * Redistributions of source code must retain the above copyright
*     notice, this list of conditions and the following disclaimer.
*   * Redistributions in binary form must reproduce the above
*     copyright notice, this list of conditions and the following
*     disclaimer in the documentation and/or other materials provided
*     with the distribution.
*   * Neither the name of the Willow Garage nor the names of its
*     contributors may be used to endorse or promote products derived
*     from this software without specific prior written permission.
*
*  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
*  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
*  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
*  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
*  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
*  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
*  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
*  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
*  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
*  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
*  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
*  POSSIBILITY OF SUCH DAMAGE.
*********************************************************************/

/** \author Ioan Sucan, Lorenzo Terenzi, JunChen */

#ifndef ROBOT_SELF_FILTER_GEOMETRY_SHAPE_H_
#define ROBOT_SELF_FILTER_GEOMETRY_SHAPE_H_

#include <tf2/LinearMath/Vector3.h>

#include <memory>
#include <vector>

namespace robot_self_filter_geometry
{

/// Shape kinds supported by the geometry and model layers.
enum ShapeType
{
  UNKNOWN_SHAPE,
  SPHERE,
  CYLINDER,
  BOX,
  MESH
};

/**
 * \brief Pose-free collision geometry in its local frame.
 *
 * Shape instances describe the static dimensions parsed from URDF or mesh
 * resources. They do not store link poses, scale/padding expansion, or runtime
 * acceleration data; those belong to Body instances created from a Shape.
 */
class Shape
{
public:
  explicit Shape(ShapeType type = UNKNOWN_SHAPE) : type_(type) {}
  virtual ~Shape() = default;

  ShapeType getType() const { return type_; }
  virtual std::unique_ptr<Shape> clone() const = 0;

protected:
  ShapeType type_;
};

/// Sphere dimensions in the shape-local frame.
class Sphere : public Shape
{
public:
  Sphere() : Shape(SPHERE), radius(0.0) {}
  explicit Sphere(double r) : Shape(SPHERE), radius(r) {}

  double radius;

  std::unique_ptr<Shape> clone() const override { return std::make_unique<Sphere>(*this); }
};

/// Cylinder dimensions in the shape-local frame, with its axis along local Z.
class Cylinder : public Shape
{
public:
  Cylinder() : Shape(CYLINDER), length(0.0), radius(0.0) {}
  explicit Cylinder(double r, double l) : Shape(CYLINDER), length(l), radius(r) {}

  double length, radius;

  std::unique_ptr<Shape> clone() const override { return std::make_unique<Cylinder>(*this); }
};

/// Axis-aligned box dimensions in the shape-local frame.
class BoxShape : public Shape
{
public:
  BoxShape() : Shape(BOX)
  {
    size[0] = size[1] = size[2] = 0.0;
  }

  explicit BoxShape(double x, double y, double z) : Shape(BOX)
  {
    size[0] = x;
    size[1] = y;
    size[2] = z;
  }

  double size[3];

  std::unique_ptr<Shape> clone() const override { return std::make_unique<BoxShape>(*this); }
};

/**
 * \brief Triangle mesh in the shape-local frame.
 *
 * Callers provide vertices in their final model units. Triangle indices are
 * grouped as triples, and normals are kept one-per-triangle for Body
 * construction. Resource retrieval and file-format parsing belong upstream.
 */
class Mesh : public Shape
{
public:
  Mesh() : Shape(MESH) {}
  Mesh(std::vector<tf2::Vector3> vertices,
       std::vector<unsigned int> triangles,
       std::vector<tf2::Vector3> normals)
    : Shape(MESH),
      vertices_(std::move(vertices)),
      triangles_(std::move(triangles)),
      normals_(std::move(normals))
  {
  }

  const std::vector<tf2::Vector3> &getVertices() const { return vertices_; }
  const std::vector<unsigned int> &getTriangles() const { return triangles_; }
  const std::vector<tf2::Vector3> &getNormals() const { return normals_; }
  std::size_t vertexCount() const { return vertices_.size(); }
  std::size_t triangleCount() const { return triangles_.size() / 3; }
  /// Applies an additional per-axis mesh scale and refreshes triangle normals.
  void applyMeshScale(double sx, double sy, double sz);
  std::unique_ptr<Shape> clone() const override { return std::make_unique<Mesh>(*this); }

private:
  std::vector<tf2::Vector3> vertices_;
  std::vector<unsigned int> triangles_;
  std::vector<tf2::Vector3> normals_;
};

/// Builds a mesh from explicit vertices and triangle indices.
std::unique_ptr<Mesh> createMeshFromVertices(const std::vector<tf2::Vector3> &vertices,
                                             const std::vector<unsigned int> &triangles);
/// Builds a mesh from a flat triangle soup, deduplicating equal vertices.
std::unique_ptr<Mesh> createMeshFromVertices(const std::vector<tf2::Vector3> &source);

}  // namespace robot_self_filter_geometry

#endif  // ROBOT_SELF_FILTER_GEOMETRY_SHAPE_H_
