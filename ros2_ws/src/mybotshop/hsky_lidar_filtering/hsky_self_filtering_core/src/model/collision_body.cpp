// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#include "hsky_self_filtering_core/model/collision_body.h"

#include <algorithm>
#include <cmath>
#include <memory>
#include <iterator>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <urdf/model.h>
#include <utility>
#include <vector>

#include "hsky_self_filtering_core/geometry/body_factory.h"
#include "hsky_self_filtering_core/geometry/shape.h"
#include "mesh_loader.hpp"
#include "urdf_selection.hpp"

namespace robot_self_filter_model
{
namespace
{

const char * urdfGeometryTypeName(int geometry_type)
{
  switch (geometry_type) {
    case urdf::Geometry::SPHERE:
      return "sphere";
    case urdf::Geometry::BOX:
      return "box";
    case urdf::Geometry::CYLINDER:
      return "cylinder";
    case urdf::Geometry::MESH:
      return "mesh";
    default:
      return "unknown";
  }
}

bool isIdentityMeshScale(double x, double y, double z)
{
  constexpr double kEps = 1e-9;
  return std::abs(x - 1.0) < kEps && std::abs(y - 1.0) < kEps && std::abs(z - 1.0) < kEps;
}

double requireValidMeshScale(
  double value, const char * axis_name,
  const std::string & mesh_filename)
{
  if (std::isfinite(value) && value > 0.0) {
    return value;
  }

  std::ostringstream stream;
  stream << "Mesh '" << mesh_filename << "' has invalid scale." << axis_name << "=" << value;
  throw std::runtime_error(stream.str());
}

std::unique_ptr<robot_self_filter_geometry::Shape> createShapeFromUrdfPrimitive(
  const urdf::Geometry & geometry)
{
  switch (geometry.type) {
    case urdf::Geometry::SPHERE: {
        const auto * sphere = dynamic_cast<const urdf::Sphere *>(&geometry);
        if (!sphere) {
          throw std::runtime_error("URDF sphere collision entry could not be cast");
        }
        return std::make_unique<robot_self_filter_geometry::Sphere>(sphere->radius);
      }
    case urdf::Geometry::BOX: {
        const auto * box = dynamic_cast<const urdf::Box *>(&geometry);
        if (!box) {
          throw std::runtime_error("URDF box collision entry could not be cast");
        }
        return std::make_unique<robot_self_filter_geometry::BoxShape>(
          box->dim.x, box->dim.y,
          box->dim.z);
      }
    case urdf::Geometry::CYLINDER: {
        const auto * cylinder = dynamic_cast<const urdf::Cylinder *>(&geometry);
        if (!cylinder) {
          throw std::runtime_error("URDF cylinder collision entry could not be cast");
        }
        return std::make_unique<robot_self_filter_geometry::Cylinder>(
          cylinder->radius,
          cylinder->length);
      }
    default:
      throw std::runtime_error(
              std::string("Unsupported primitive collision geometry type '") +
              urdfGeometryTypeName(geometry.type) + "'");
  }
}

std::unique_ptr<robot_self_filter_geometry::Shape> createShapeFromUrdfMesh(
  const urdf::Mesh & mesh)
{
  if (mesh.filename.empty()) {
    throw std::runtime_error("URDF mesh collision entry has an empty filename");
  }

  const double mesh_scale_x = requireValidMeshScale(mesh.scale.x, "x", mesh.filename);
  const double mesh_scale_y = requireValidMeshScale(mesh.scale.y, "y", mesh.filename);
  const double mesh_scale_z = requireValidMeshScale(mesh.scale.z, "z", mesh.filename);

  const MeshTriangleSoup mesh_data = loadMeshTriangleSoup(mesh.filename);
  std::unique_ptr<robot_self_filter_geometry::Mesh> mesh_shape =
    robot_self_filter_geometry::createMeshFromVertices(mesh_data.vertices);

  if (!mesh_shape) {
    throw std::runtime_error(
            "Failed to construct mesh collision geometry from '" + mesh.filename + "'");
  }

  if (!isIdentityMeshScale(mesh_scale_x, mesh_scale_y, mesh_scale_z)) {
    mesh_shape->applyMeshScale(mesh_scale_x, mesh_scale_y, mesh_scale_z);
  }

  return mesh_shape;
}

std::unique_ptr<robot_self_filter_geometry::Shape> createShapeFromUrdfGeometry(
  const urdf::Geometry * geometry)
{
  if (!geometry) {
    throw std::runtime_error("URDF collision entry has no geometry");
  }

  if (geometry->type == urdf::Geometry::MESH) {
    const auto * mesh = dynamic_cast<const urdf::Mesh *>(geometry);
    if (!mesh) {
      throw std::runtime_error("URDF mesh collision entry could not be cast");
    }
    return createShapeFromUrdfMesh(*mesh);
  }

  return createShapeFromUrdfPrimitive(*geometry);
}

bool linkHasCollisionGeometry(const urdf::LinkSharedPtr & link)
{
  if (!link) {
    return false;
  }
  if (link->collision && link->collision->geometry) {
    return true;
  }
  return std::any_of(
    link->collision_array.begin(), link->collision_array.end(),
    [](const urdf::CollisionSharedPtr & collision) {
      return collision && collision->geometry;
    });
}

}  // namespace

urdf::Model parseUrdfModel(const std::string & robot_description)
{
  urdf::Model urdf_model;
  if (!urdf_model.initString(robot_description)) {
    throw std::runtime_error("Failed to parse robot_description as URDF");
  }
  return urdf_model;
}

LinkExpansions resolveUrdfLinkExpansions(
  const urdf::Model & urdf_model,
  const UrdfModelSource & source)
{
  const std::set<std::string> includes(
    source.include_links.begin(), source.include_links.end());
  const std::set<std::string> optional_includes(
    source.optional_include_links.begin(), source.optional_include_links.end());
  const std::set<std::string> excludes(
    source.exclude_links.begin(), source.exclude_links.end());
  std::vector<std::string> selected_names;
  if (source.auto_discover_collision_links) {
    std::vector<urdf::LinkSharedPtr> urdf_links;
    urdf_model.getLinks(urdf_links);
    for (const auto & link : urdf_links) {
      if (!linkHasCollisionGeometry(link)) {
        continue;
      }
      if ((!includes.empty() || !optional_includes.empty()) &&
        includes.count(link->name) == 0U &&
        optional_includes.count(link->name) == 0U)
      {
        continue;
      }
      if (excludes.count(link->name) != 0U) {
        continue;
      }
      selected_names.push_back(link->name);
    }
  } else {
    for (const auto & name : source.include_links) {
      if (excludes.count(name) == 0U) {
        selected_names.push_back(name);
      }
    }
    for (const auto & name : source.optional_include_links) {
      if (excludes.count(name) == 0U && urdf_model.getLink(name)) {
        selected_names.push_back(name);
      }
    }
  }

  std::sort(selected_names.begin(), selected_names.end());
  selected_names.erase(
    std::unique(selected_names.begin(), selected_names.end()), selected_names.end());
  if (selected_names.empty()) {
    throw std::runtime_error("URDF model selection produced zero collision links");
  }

  LinkExpansions resolved_link_expansions;
  for (const auto & name : selected_names) {
    const auto expansion_it = source.link_expansions.find(name);
    resolved_link_expansions.emplace(
      name,
      expansion_it == source.link_expansions.end() ?
      source.default_expansion : expansion_it->second);
  }
  return resolved_link_expansions;
}

namespace
{
CollisionBodies buildCollisionBodiesFromUrdfModel(
  const urdf::Model & urdf_model,
  const LinkExpansions & link_expansions)
{
  CollisionBodies collision_bodies;
  for (const auto & link_expansion : link_expansions) {
    const std::string & link_name = link_expansion.first;
    const auto link = urdf_model.getLink(link_name);
    if (!link) {
      throw std::runtime_error(
              "Requested link '" + link_name + "' was not found in the URDF");
    }

    std::vector<urdf::CollisionSharedPtr> collision_entries = link->collision_array;
    if (collision_entries.empty() && link->collision && link->collision->geometry) {
      collision_entries.push_back(link->collision);
    }
    if (collision_entries.empty()) {
      throw std::runtime_error(
              "Requested link '" + link_name + "' has no collision geometry");
    }

    std::size_t valid_entries_for_link = 0U;
    for (const auto & collision_entry : collision_entries) {
      if (!collision_entry || !collision_entry->geometry) {
        continue;
      }

      std::unique_ptr<robot_self_filter_geometry::Shape> shape =
        createShapeFromUrdfGeometry(collision_entry->geometry.get());
      std::unique_ptr<robot_self_filter_geometry::Body> body =
        robot_self_filter_geometry::createExpandedBodyFromShape(
        *shape, link_expansion.second);
      if (!body) {
        throw std::runtime_error(
                "Failed to create expanded collision body for link '" + link_name + "'");
      }

      CollisionBody collision_body;
      collision_body.parent_frame = link_name;
      collision_body.pose_in_parent = tf2::Transform(
        tf2::Quaternion(
          collision_entry->origin.rotation.x,
          collision_entry->origin.rotation.y,
          collision_entry->origin.rotation.z,
          collision_entry->origin.rotation.w),
        tf2::Vector3(
          collision_entry->origin.position.x,
          collision_entry->origin.position.y,
          collision_entry->origin.position.z));
      collision_body.body = std::move(body);

      collision_bodies.push_back(std::move(collision_body));
      ++valid_entries_for_link;
    }

    if (valid_entries_for_link == 0U) {
      throw std::runtime_error(
              "Link '" + link_name + "' did not produce any valid collision bodies");
    }
  }

  if (collision_bodies.empty()) {
    throw std::runtime_error("Link model configuration produced zero collision bodies");
  }
  return collision_bodies;
}

}  // namespace

CollisionBodies buildCollisionBodies(const ModelSource & source)
{
  if (const auto * urdf_source = boost::get<UrdfModelSource>(&source)) {
    const urdf::Model urdf_model = parseUrdfModel(urdf_source->robot_description);
    const LinkExpansions resolved_link_expansions = resolveUrdfLinkExpansions(
      urdf_model,
      *urdf_source);
    auto bodies = buildCollisionBodiesFromUrdfModel(urdf_model, resolved_link_expansions);
    if (!urdf_source->attached_boxes.empty()) {
      auto boxes = buildCollisionBodiesFromFrameAttachedBoxes(urdf_source->attached_boxes);
      std::move(boxes.begin(), boxes.end(), std::back_inserter(bodies));
    }
    return bodies;
  }
  return buildCollisionBodiesFromFrameAttachedBoxes(boost::get<FrameAttachedBoxModelSource>(source).boxes);
}

// Used only for testing and debugging, not in production code.
CollisionBodies buildCollisionBodiesFromLinkExpansions(
  const std::string & robot_description,
  const LinkExpansions & link_expansions)
{
  const urdf::Model urdf_model = parseUrdfModel(robot_description);
  return buildCollisionBodiesFromUrdfModel(urdf_model, link_expansions);
}

CollisionBodies buildCollisionBodiesFromFrameAttachedBoxes(
  const FrameAttachedBoxes & boxes)
{
  CollisionBodies collision_bodies;
  collision_bodies.reserve(boxes.size());
  for (const auto & box : boxes) {
    const double size_x = box.max[0] - box.min[0];
    const double size_y = box.max[1] - box.min[1];
    const double size_z = box.max[2] - box.min[2];
    const tf2::Vector3 center(
      (box.min[0] + box.max[0]) * 0.5,
      (box.min[1] + box.max[1]) * 0.5,
      (box.min[2] + box.max[2]) * 0.5);

    const robot_self_filter_geometry::BoxShape box_shape(size_x, size_y, size_z);
    std::unique_ptr<robot_self_filter_geometry::Body> body =
      robot_self_filter_geometry::createBodyFromShape(box_shape);
    if (!body) {
      throw std::runtime_error(
              "Failed to create attached-box collision body for '" + box.name + "'");
    }

    CollisionBody collision_body;
    // CheckGroup resolves this frame exactly like a URDF link, so both model
    // sources share the same transform and mathematical filtering path.
    collision_body.parent_frame = box.frame_id;
    collision_body.pose_in_parent = tf2::Transform(
      tf2::Quaternion::getIdentity(), center);
    collision_body.body = std::move(body);
    collision_bodies.push_back(std::move(collision_body));
  }
  return collision_bodies;
}

}  // namespace robot_self_filter_model
