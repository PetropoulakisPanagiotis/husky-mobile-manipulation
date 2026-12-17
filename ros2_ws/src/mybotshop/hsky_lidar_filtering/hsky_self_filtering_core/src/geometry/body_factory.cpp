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

#include "hsky_self_filtering_core/geometry/body_factory.h"

#include <memory>

namespace robot_self_filter_geometry
{
namespace
{

template<typename ShapeT, typename BodyT>
std::unique_ptr<Body> createTypedBody(const Shape & shape)
{
  const auto * typed_shape = dynamic_cast<const ShapeT *>(&shape);
  if (!typed_shape) {
    return nullptr;
  }
  return std::make_unique<BodyT>(*typed_shape);
}

bool applyExpansion(Body & body, const GeometryExpansion & expansion)
{
  switch (body.getType()) {
    case SPHERE:
      {
        auto * sphere_body = dynamic_cast<SphereBody *>(&body);
        if (!sphere_body) {
          return false;
        }
        sphere_body->setScale(expansion.generic_scale);
        sphere_body->setPadding(expansion.generic_padding);
        return true;
      }
    case BOX:
      {
        auto * box_body = dynamic_cast<OrientedBoxBody *>(&body);
        if (!box_body) {
          return false;
        }
        box_body->setScale(
          expansion.box_scale[0], expansion.box_scale[1], expansion.box_scale[2]);
        box_body->setPadding(
          expansion.box_padding[0], expansion.box_padding[1], expansion.box_padding[2]);
        return true;
      }
    case CYLINDER:
      {
        auto * cylinder_body = dynamic_cast<CylinderBody *>(&body);
        if (!cylinder_body) {
          return false;
        }
        cylinder_body->setScale(
          expansion.cylinder_scale[0], expansion.cylinder_scale[1]);
        cylinder_body->setPadding(
          expansion.cylinder_padding[0], expansion.cylinder_padding[1]);
        return true;
      }
    case MESH:
      {
        auto * mesh_body = dynamic_cast<ConvexMeshBody *>(&body);
        if (!mesh_body) {
          return false;
        }
        mesh_body->setScale(expansion.generic_scale);
        mesh_body->setPadding(expansion.generic_padding);
        return true;
      }
    default:
      return false;
  }
}

}  // namespace

std::unique_ptr<Body> createBodyFromShape(const Shape & shape)
{
  switch (shape.getType()) {
    case BOX:
      return createTypedBody<BoxShape, OrientedBoxBody>(shape);
    case SPHERE:
      return createTypedBody<Sphere, SphereBody>(shape);
    case CYLINDER:
      return createTypedBody<Cylinder, CylinderBody>(shape);
    case MESH:
      return createTypedBody<Mesh, ConvexMeshBody>(shape);
    default:
      return nullptr;
  }
}

std::unique_ptr<Body> createExpandedBodyFromShape(
  const Shape & shape,
  const GeometryExpansion & expansion)
{
  std::unique_ptr<Body> body = createBodyFromShape(shape);
  if (!body || !applyExpansion(*body, expansion)) {
    return nullptr;
  }
  return body;
}

}  // namespace robot_self_filter_geometry
