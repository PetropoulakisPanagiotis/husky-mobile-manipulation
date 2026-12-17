// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#include "common/marker/model_markers.hpp"

#include <cstddef>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/point.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include "hsky_self_filtering_core/geometry/body.h"

namespace robot_self_filter_ros
{
namespace
{

void configureMarkerFrameAndPose(
  const robot_self_filter_model::CollisionBody & collision_body,
  visualization_msgs::msg::Marker & marker)
{
  marker.header.frame_id = collision_body.parent_frame;
  marker.frame_locked = true;

  const tf2::Vector3 & origin = collision_body.pose_in_parent.getOrigin();
  marker.pose.position.x = origin.x();
  marker.pose.position.y = origin.y();
  marker.pose.position.z = origin.z();
  const tf2::Quaternion & rotation = collision_body.pose_in_parent.getRotation();
  marker.pose.orientation.x = rotation.x();
  marker.pose.orientation.y = rotation.y();
  marker.pose.orientation.z = rotation.z();
  marker.pose.orientation.w = rotation.w();
}

visualization_msgs::msg::Marker makeFrameAttachedBoxMarker(
  const robot_self_filter_model::CollisionBody & collision_body,
  const int id)
{
  const auto * box = dynamic_cast<const robot_self_filter_geometry::OrientedBoxBody *>(
    collision_body.body.get());
  if (!box) {
    throw std::runtime_error(
            "Attached-box marker requires a box body for frame '" +
            collision_body.parent_frame + "'");
  }

  visualization_msgs::msg::Marker marker;
  configureMarkerFrameAndPose(collision_body, marker);
  // A zero timestamp plus frame_locked makes RViz resolve the latest vehicle
  // transform every render frame without scan-rate stepping.
  marker.ns = "self_filter_attached_boxes";
  marker.id = id;
  marker.type = visualization_msgs::msg::Marker::CUBE;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.scale.x = 2.0 * box->getScaledHalfLength();
  marker.scale.y = 2.0 * box->getScaledHalfWidth();
  marker.scale.z = 2.0 * box->getScaledHalfHeight();
  marker.color.r = 1.0F;
  marker.color.g = 0.15F;
  marker.color.b = 0.05F;
  marker.color.a = 0.20F;
  return marker;
}

void configureUrdfMarkerGeometry(
  const robot_self_filter_geometry::Body & body,
  visualization_msgs::msg::Marker & marker)
{
  switch (body.getType()) {
    case robot_self_filter_geometry::SPHERE:
      {
        const auto * sphere =
          dynamic_cast<const robot_self_filter_geometry::SphereBody *>(&body);
        if (!sphere) {
          throw std::logic_error("Body type reported SPHERE but has a different runtime type");
        }
        marker.type = visualization_msgs::msg::Marker::SPHERE;
        const double diameter = 2.0 * sphere->getScaledRadius();
        marker.scale.x = diameter;
        marker.scale.y = diameter;
        marker.scale.z = diameter;
        return;
      }
    case robot_self_filter_geometry::BOX:
      {
        const auto * box = dynamic_cast<const robot_self_filter_geometry::OrientedBoxBody *>(&body);
        if (!box) {
          throw std::logic_error("Body type reported BOX but has a different runtime type");
        }
        marker.type = visualization_msgs::msg::Marker::CUBE;
        marker.scale.x = 2.0 * box->getScaledHalfLength();
        marker.scale.y = 2.0 * box->getScaledHalfWidth();
        marker.scale.z = 2.0 * box->getScaledHalfHeight();
        return;
      }
    case robot_self_filter_geometry::CYLINDER:
      {
        const auto * cylinder =
          dynamic_cast<const robot_self_filter_geometry::CylinderBody *>(&body);
        if (!cylinder) {
          throw std::logic_error("Body type reported CYLINDER but has a different runtime type");
        }
        marker.type = visualization_msgs::msg::Marker::CYLINDER;
        const double diameter = 2.0 * cylinder->getScaledRadius();
        marker.scale.x = diameter;
        marker.scale.y = diameter;
        marker.scale.z = 2.0 * cylinder->getScaledHalfLength();
        return;
      }
    case robot_self_filter_geometry::MESH:
      {
        const auto * mesh =
          dynamic_cast<const robot_self_filter_geometry::ConvexMeshBody *>(&body);
        if (!mesh) {
          throw std::logic_error("Body type reported MESH but has a different runtime type");
        }
        marker.type = visualization_msgs::msg::Marker::TRIANGLE_LIST;
        marker.scale.x = 1.0;
        marker.scale.y = 1.0;
        marker.scale.z = 1.0;

        const auto & vertices = mesh->getScaledVertices();
        const auto & triangles = mesh->getTriangles();
        marker.points.reserve(triangles.size());
        for (const std::size_t vertex_index : triangles) {
          geometry_msgs::msg::Point point;
          point.x = vertices[vertex_index].x();
          point.y = vertices[vertex_index].y();
          point.z = vertices[vertex_index].z();
          marker.points.push_back(point);
        }
        return;
      }
    default:
      throw std::logic_error("Body has an unsupported runtime geometry type");
  }
}

visualization_msgs::msg::Marker makeUrdfBodyMarker(
  const robot_self_filter_model::CollisionBody & collision_body,
  const int id)
{
  if (!collision_body.body) {
    throw std::runtime_error(
            "URDF marker requires a collision body for frame '" +
            collision_body.parent_frame + "'");
  }

  visualization_msgs::msg::Marker marker;
  configureMarkerFrameAndPose(collision_body, marker);
  marker.ns = "self_filter_shapes";
  marker.id = id;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.color.a = 0.5F;
  marker.color.r = 1.0F;

  try {
    configureUrdfMarkerGeometry(*collision_body.body, marker);
  } catch (const std::exception & exception) {
    throw std::runtime_error(
            "Failed to configure marker geometry for frame '" + collision_body.parent_frame +
            "': " + exception.what());
  }
  return marker;
}

visualization_msgs::msg::MarkerArray makeMarkerArrayWithReset(
  const std::vector<visualization_msgs::msg::Marker> & markers)
{
  visualization_msgs::msg::MarkerArray marker_array;
  marker_array.markers.reserve(markers.size() + 1U);

  visualization_msgs::msg::Marker delete_all;
  if (!markers.empty()) {
    delete_all.header = markers.front().header;
  }
  // Keep the reset marker outside the ADD namespace so RViz does not reject
  // this MarkerArray as containing duplicate namespace/ID pairs.
  delete_all.action = visualization_msgs::msg::Marker::DELETEALL;
  marker_array.markers.push_back(std::move(delete_all));
  marker_array.markers.insert(
    marker_array.markers.end(), markers.begin(), markers.end());
  return marker_array;
}

}  // namespace

visualization_msgs::msg::MarkerArray makeModelMarkers(
  const robot_self_filter_model::ModelSource & model_source,
  const robot_self_filter_model::CollisionBodies & collision_bodies)
{
  if (boost::get<robot_self_filter_model::UrdfModelSource>(&model_source)) {
    std::vector<visualization_msgs::msg::Marker> marker_templates;
    marker_templates.reserve(collision_bodies.size());
    int id = 0;
    for (const auto & collision_body : collision_bodies) {
      marker_templates.push_back(makeUrdfBodyMarker(collision_body, id));
      ++id;
    }
    return makeMarkerArrayWithReset(marker_templates);
  }

  visualization_msgs::msg::MarkerArray markers;
  markers.markers.reserve(collision_bodies.size());
  int id = 0;
  for (const auto & collision_body : collision_bodies) {
    markers.markers.push_back(makeFrameAttachedBoxMarker(collision_body, id++));
  }
  return markers;
}

}  // namespace robot_self_filter_ros
