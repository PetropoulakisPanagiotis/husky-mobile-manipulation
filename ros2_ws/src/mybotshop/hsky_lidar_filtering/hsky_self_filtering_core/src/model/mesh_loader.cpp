// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#include "mesh_loader.hpp"

#include <boost/filesystem.hpp>

#include <assimp/IOStream.hpp>
#include <assimp/IOSystem.hpp>
#include <assimp/Importer.hpp>
#include <assimp/postprocess.h>
#include <assimp/scene.h>
#include <resource_retriever/retriever.hpp>
#include <tinyxml2.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace robot_self_filter_model
{
namespace
{

class ResourceIOStream final : public Assimp::IOStream
{
public:
  explicit ResourceIOStream(const resource_retriever::MemoryResource & resource)
  : resource_(resource)
  {
  }

  std::size_t Read(void * buffer, std::size_t size, std::size_t count) override
  {
    if (!buffer || size == 0U || count == 0U || position_ >= resource_.size) {
      return 0U;
    }

    const std::size_t available = resource_.size - position_;
    const std::size_t elements = std::min(count, available / size);
    const std::size_t bytes = elements * size;
    std::memcpy(buffer, resource_.data.get() + position_, bytes);
    position_ += bytes;
    return elements;
  }

  std::size_t Write(
    const void * /*buffer*/, std::size_t /*size*/, std::size_t /*count*/) override
  {
    return 0U;
  }

  aiReturn Seek(std::size_t offset, aiOrigin origin) override
  {
    std::size_t new_position = 0U;
    switch (origin) {
      case aiOrigin_SET:
        new_position = offset;
        break;
      case aiOrigin_CUR:
        if (offset > resource_.size - position_) {
          return aiReturn_FAILURE;
        }
        new_position = position_ + offset;
        break;
      case aiOrigin_END:
        if (offset > resource_.size) {
          return aiReturn_FAILURE;
        }
        new_position = resource_.size - offset;
        break;
      default:
        return aiReturn_FAILURE;
    }

    if (new_position > resource_.size) {
      return aiReturn_FAILURE;
    }
    position_ = new_position;
    return aiReturn_SUCCESS;
  }

  std::size_t Tell() const override {return position_;}
  std::size_t FileSize() const override {return resource_.size;}
  void Flush() override {}

private:
  resource_retriever::MemoryResource resource_;
  std::size_t position_{0U};
};

/** Assimp I/O backed by resource_retriever with a preloaded primary resource. */
class CachedResourceIOSystem final : public Assimp::IOSystem
{
public:
  CachedResourceIOSystem(
    const std::string & primary_uri,
    const resource_retriever::MemoryResource & primary_resource)
  {
    resources_.emplace(primary_uri, primary_resource);
  }

  bool Exists(const char * file) const override
  {
    return resource(file) != nullptr;
  }

  char getOsSeparator() const override {return '/';}

  Assimp::IOStream * Open(const char * file, const char * /*mode*/ = "rb") override
  {
    const auto * loaded = resource(file);
    return loaded ? new ResourceIOStream(*loaded) : nullptr;
  }

  void Close(Assimp::IOStream * stream) override {delete stream;}

private:
  const resource_retriever::MemoryResource * resource(const char * file) const
  {
    if (!file || file[0] == '\0') {
      return nullptr;
    }

    const std::string uri(file);
    const auto cached = resources_.find(uri);
    if (cached != resources_.end()) {
      return &cached->second;
    }
    if (failed_resources_.count(uri) != 0U) {
      return nullptr;
    }

    try {
      auto inserted = resources_.emplace(uri, retriever_.get(uri));
      if (inserted.first->second.size == 0U) {
        resources_.erase(inserted.first);
        failed_resources_.insert(uri);
        return nullptr;
      }
      return &inserted.first->second;
    } catch (const std::exception &) {
      failed_resources_.insert(uri);
      return nullptr;
    }
  }

  mutable resource_retriever::Retriever retriever_;
  mutable std::map<std::string, resource_retriever::MemoryResource> resources_;
  mutable std::set<std::string> failed_resources_;
};

float colladaUnitScale(
  const std::string & resource_uri,
  const resource_retriever::MemoryResource & resource)
{
  tinyxml2::XMLDocument document;
  const char * data = reinterpret_cast<const char *>(resource.data.get());
  if (document.Parse(data, resource.size) != tinyxml2::XML_SUCCESS) {
    return 1.0F;
  }

  const auto * collada = document.FirstChildElement("COLLADA");
  const auto * asset = collada ? collada->FirstChildElement("asset") : nullptr;
  const auto * unit = asset ? asset->FirstChildElement("unit") : nullptr;
  if (!unit || !unit->FindAttribute("meter")) {
    return 1.0F;
  }

  float scale = 1.0F;
  if (unit->QueryFloatAttribute("meter", &scale) != tinyxml2::XML_SUCCESS ||
    !std::isfinite(scale) || scale <= 0.0F)
  {
    throw std::runtime_error(
            "DAE mesh '" + resource_uri + "' has an invalid COLLADA unit meter value");
  }
  return scale;
}

void appendTriangleVerticesFromAssimpNode(
  const aiScene * scene,
  const aiNode * node,
  const aiMatrix4x4 & parent_transform,
  bool apply_node_transform,
  float scale,
  const std::string & resource_uri,
  std::vector<tf2::Vector3> & vertices)
{
  if (!node) {
    return;
  }

  // Assimp's synthetic scene root applies its own axis and COLLADA-unit
  // conversion. The model layer preserves DAE coordinates for URDF and applies
  // the unit metadata exactly once below, so only authored visual-scene node
  // transforms participate in the root-to-child chain.
  const aiMatrix4x4 transform = apply_node_transform ?
    parent_transform * node->mTransformation : parent_transform;
  for (std::uint32_t i = 0U; i < node->mNumMeshes; ++i) {
    const std::uint32_t mesh_index = node->mMeshes[i];
    if (mesh_index >= scene->mNumMeshes || !scene->mMeshes[mesh_index]) {
      throw std::runtime_error(
              "DAE mesh '" + resource_uri + "' contains an invalid scene mesh index");
    }

    const aiMesh * input_mesh = scene->mMeshes[mesh_index];
    for (std::uint32_t face_index = 0U; face_index < input_mesh->mNumFaces; ++face_index) {
      const aiFace & face = input_mesh->mFaces[face_index];
      // aiProcess_Triangulate guarantees three-index polygon faces. Ignore
      // point/line primitives split out by aiProcess_SortByPType.
      if (face.mNumIndices != 3U) {
        continue;
      }
      for (std::uint32_t corner = 0U; corner < 3U; ++corner) {
        const std::uint32_t vertex_index = face.mIndices[corner];
        if (vertex_index >= input_mesh->mNumVertices) {
          throw std::runtime_error(
                  "DAE mesh '" + resource_uri + "' contains an invalid face vertex index");
        }
        aiVector3D point = input_mesh->mVertices[vertex_index];
        point *= transform;
        point *= scale;
        vertices.emplace_back(point.x, point.y, point.z);
      }
    }
  }

  for (std::uint32_t i = 0U; i < node->mNumChildren; ++i) {
    appendTriangleVerticesFromAssimpNode(
      scene, node->mChildren[i], transform, true, scale, resource_uri, vertices);
  }
}

MeshTriangleSoup parseDae(
  const std::string & resource_uri,
  const resource_retriever::MemoryResource & resource)
{
  Assimp::Importer importer;
  importer.SetIOHandler(new CachedResourceIOSystem(resource_uri, resource));
  const aiScene * scene = importer.ReadFile(
    resource_uri,
    aiProcess_SortByPType |
    aiProcess_GenNormals |
    aiProcess_Triangulate |
    aiProcess_GenUVCoords |
    aiProcess_FlipUVs);
  if (!scene || !scene->HasMeshes()) {
    throw std::runtime_error(
            "Failed to parse DAE mesh '" + resource_uri + "': " + importer.GetErrorString());
  }

  MeshTriangleSoup result;
  appendTriangleVerticesFromAssimpNode(
    scene, scene->mRootNode, aiMatrix4x4(), false,
    colladaUnitScale(resource_uri, resource), resource_uri, result.vertices);
  if (result.vertices.size() < 3U) {
    throw std::runtime_error("DAE mesh '" + resource_uri + "' contains no usable triangles");
  }
  return result;
}

MeshTriangleSoup parseBinaryStl(
  const std::string & resource_uri,
  const resource_retriever::MemoryResource & resource)
{
  constexpr std::size_t kHeaderBytes = 84U;
  constexpr std::size_t kTriangleBytes = 50U;
  if (resource.size < kHeaderBytes) {
    throw std::runtime_error(
            "Binary STL mesh '" + resource_uri + "' is shorter than its 84-byte header");
  }

  const auto * data = resource.data.get();
  std::uint32_t triangle_count = 0U;
  std::memcpy(&triangle_count, data + 80U, sizeof(triangle_count));
  if (triangle_count >
    (std::numeric_limits<std::size_t>::max() - kHeaderBytes) / kTriangleBytes)
  {
    throw std::runtime_error("Binary STL mesh '" + resource_uri + "' is too large");
  }

  const std::size_t required_bytes =
    kHeaderBytes + static_cast<std::size_t>(triangle_count) * kTriangleBytes;
  if (required_bytes > resource.size) {
    throw std::runtime_error(
            "Binary STL mesh '" + resource_uri + "' has a truncated triangle table");
  }
  if (triangle_count > std::numeric_limits<std::size_t>::max() / 3U) {
    throw std::runtime_error("Binary STL mesh '" + resource_uri + "' has too many triangles");
  }

  MeshTriangleSoup result;
  result.vertices.reserve(static_cast<std::size_t>(triangle_count) * 3U);
  const std::uint8_t * triangle = data + kHeaderBytes;
  for (std::uint32_t i = 0U; i < triangle_count; ++i) {
    float coordinates[9];
    std::memcpy(coordinates, triangle + 12U, sizeof(coordinates));
    result.vertices.emplace_back(coordinates[0], coordinates[1], coordinates[2]);
    result.vertices.emplace_back(coordinates[3], coordinates[4], coordinates[5]);
    result.vertices.emplace_back(coordinates[6], coordinates[7], coordinates[8]);
    triangle += kTriangleBytes;
  }
  if (result.vertices.empty()) {
    throw std::runtime_error("Binary STL mesh '" + resource_uri + "' contains no triangles");
  }
  return result;
}

}  // namespace

MeshTriangleSoup loadMeshTriangleSoup(const std::string & resource_uri)
{
  if (resource_uri.empty()) {
    throw std::runtime_error("Mesh resource URI is empty");
  }

  resource_retriever::MemoryResource resource;
  try {
    resource_retriever::Retriever retriever;
    resource = retriever.get(resource_uri);
  } catch (const std::exception & exception) {
    throw std::runtime_error(
            "Failed to retrieve mesh '" + resource_uri + "': " + exception.what());
  }
  if (resource.size == 0U) {
    throw std::runtime_error("Mesh '" + resource_uri + "' resolved to empty data");
  }

  const std::string extension = boost::filesystem::path(resource_uri).extension().string();
  if (extension == ".dae" || extension == ".DAE") {
    return parseDae(resource_uri, resource);
  }
  return parseBinaryStl(resource_uri, resource);
}

}  // namespace robot_self_filter_model
