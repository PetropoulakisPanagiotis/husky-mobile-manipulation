// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#ifndef ROBOT_SELF_FILTER_MODEL_MESH_LOADER_HPP_
#define ROBOT_SELF_FILTER_MODEL_MESH_LOADER_HPP_

#include <string>
#include <vector>

#include <tf2/LinearMath/Vector3.h>

namespace robot_self_filter_model
{

/// Model-layer result of resolving and decoding one mesh resource.
struct MeshTriangleSoup
{
  std::vector<tf2::Vector3> vertices;
};

/**
 * \brief Resolves a mesh URI and decodes it into a flat triangle vertex stream.
 *
 * DAE resources retain COLLADA unit conversion and nested-node transforms.
 * Every other extension retains the legacy binary-STL interpretation. The
 * returned geometry is pose-free and ready for geometry::createMeshFromVertices().
 */
MeshTriangleSoup loadMeshTriangleSoup(const std::string & resource_uri);

}  // namespace robot_self_filter_model

#endif  // ROBOT_SELF_FILTER_MODEL_MESH_LOADER_HPP_
