// SPDX-License-Identifier: BSD-3-Clause
#include "hsky_self_filtering_core/model/visual_ray_model.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include <BulletCollision/CollisionShapes/btBvhTriangleMeshShape.h>
#include <BulletCollision/CollisionShapes/btTriangleMesh.h>

#include "mesh_loader.hpp"
#include "urdf_selection.hpp"

namespace robot_self_filter_model
{
namespace
{
constexpr double kMiss = std::numeric_limits<double>::infinity();

btVector3 toBullet(const tf2::Vector3 & v) {return btVector3(v.x(), v.y(), v.z());}
tf2::Vector3 fromBullet(const btVector3 & v) {return tf2::Vector3(v.x(), v.y(), v.z());}

// Bullet visits only BVH leaves crossed by the segment. Test their triangles
// from both sides and retain the nearest surface in the sensor's clipping range.
struct TriangleHits final : btTriangleCallback
{
  TriangleHits(const tf2::Vector3 & origin, const tf2::Vector3 & direction, double near, double far)
  : origin(origin), direction(direction), near(near), far(far) {}

  void processTriangle(btVector3 * triangle, int, int) override
  {
    const auto a = fromBullet(triangle[0]);
    const auto e1 = fromBullet(triangle[1]) - a;
    const auto e2 = fromBullet(triangle[2]) - a;
    const auto p = direction.cross(e2);
    const double det = e1.dot(p);
    if (det == 0.0) {return;}
    const auto offset = origin - a;
    const double u = offset.dot(p) / det;
    if (u < 0.0 || u > 1.0) {return;}
    const auto q = offset.cross(e1);
    const double v = direction.dot(q) / det;
    if (v < 0.0 || u + v > 1.0) {return;}
    const double range = e2.dot(q) / det;
    if (near <= range && range <= far && range < hit) {hit = range;}
  }

  const tf2::Vector3 & origin;
  const tf2::Vector3 & direction;
  double near, far;
  double hit = kMiss;
};

struct RayInterval
{
  double enter = -kMiss;
  double leave = kMiss;
  void clip(double start, double end)
  {
    enter = std::max(enter, std::min(start, end));
    leave = std::min(leave, std::max(start, end));
  }
  double firstSurface(double near, double far) const
  {
    if (enter > leave) {return kMiss;}
    const double surface = enter >= near ? enter : leave;
    return surface >= near && surface <= far ? surface : kMiss;
  }
};

struct Visual
{
  explicit Visual(const urdf::Visual & entry)
  : type(entry.geometry->type),
    link_T_visual(tf2::Quaternion(entry.origin.rotation.x, entry.origin.rotation.y,
      entry.origin.rotation.z, entry.origin.rotation.w),
      tf2::Vector3(entry.origin.position.x, entry.origin.position.y, entry.origin.position.z))
  {
    switch (type) {
      case urdf::Geometry::BOX: {
        const auto & box = static_cast<const urdf::Box &>(*entry.geometry);
        half_size = tf2::Vector3(box.dim.x, box.dim.y, box.dim.z) * 0.5;
        break;
      }
      case urdf::Geometry::CYLINDER: {
        const auto & cylinder = static_cast<const urdf::Cylinder &>(*entry.geometry);
        half_size = tf2::Vector3(cylinder.radius, cylinder.radius, cylinder.length * 0.5);
        break;
      }
      case urdf::Geometry::SPHERE: {
        const auto & sphere = static_cast<const urdf::Sphere &>(*entry.geometry);
        half_size = tf2::Vector3(sphere.radius, sphere.radius, sphere.radius);
        break;
      }
      case urdf::Geometry::MESH: {
        const auto & mesh = static_cast<const urdf::Mesh &>(*entry.geometry);
        const tf2::Vector3 scale(mesh.scale.x, mesh.scale.y, mesh.scale.z);
        if (!(scale.x() > 0 && scale.y() > 0 && scale.z() > 0 && std::isfinite(scale.length2()))) {
          throw std::runtime_error("Invalid visual mesh scale for " + mesh.filename);
        }
        auto soup = loadMeshTriangleSoup(mesh.filename);
        tf2::Vector3 low(kMiss, kMiss, kMiss), high(-kMiss, -kMiss, -kMiss);
        triangles = std::make_unique<btTriangleMesh>();
        for (std::size_t i = 0; i < soup.vertices.size(); i += 3) {
          btVector3 triangle[3];
          for (std::size_t j = 0; j < 3; ++j) {
            triangle[j] = toBullet(soup.vertices[i + j] * scale);
            const tf2::Vector3 vertex = fromBullet(triangle[j]);
            if (!std::isfinite(vertex.length2())) {
              throw std::runtime_error("Invalid visual mesh vertex in " + mesh.filename);
            }
            low.setMin(vertex);
            high.setMax(vertex);
          }
          triangles->addTriangle(triangle[0], triangle[1], triangle[2], false);
        }
        bvh = std::make_unique<btBvhTriangleMeshShape>(triangles.get(), true);
        local_center = (low + high) * 0.5;
        half_size = (high - low) * 0.5;
        break;
      }
      default:
        throw std::runtime_error("Unsupported URDF visual geometry");
    }
    radius = type == urdf::Geometry::SPHERE ? half_size.x() : half_size.length();
  }

  void setPose(const tf2::Transform & frame_T_link)
  {
    const tf2::Transform frame_T_visual = frame_T_link * link_T_visual;
    visual_T_frame = frame_T_visual.inverse();
    center = frame_T_visual * local_center;
  }

  double firstHit(const tf2::Vector3 & origin, const tf2::Vector3 & direction,
    double near, double far) const
  {
    // Reject ray segments outside the visual's bounding sphere before transforming.
    const auto to_center = center - origin;
    const double projected = std::max(near, std::min(far, direction.dot(to_center)));
    if ((to_center - direction * projected).length2() > radius * radius + 1e-12) {return kMiss;}

    const auto o = visual_T_frame * origin;
    const auto d = visual_T_frame.getBasis() * direction;
    if (bvh) {
      TriangleHits query(o, d, near, far);
      // BVH traversal uses btScalar. Expand only its endpoints by a micron to
      // include boundary triangles. The double-precision surface test clips exactly.
      bvh->performRaycast(&query, toBullet(o + (near - 1e-6) * d), toBullet(o + (far + 1e-6) * d));
      return query.hit;
    }

    RayInterval interval;
    if (type != urdf::Geometry::BOX) {
      // A sphere uses the full quadratic. A cylinder intersects its infinite
      // radial cylinder with the two axial cap planes below.
      const bool sphere = type == urdf::Geometry::SPHERE;
      const tf2::Vector3 radial_o(o.x(), o.y(), sphere ? o.z() : 0.0);
      const tf2::Vector3 radial_d(d.x(), d.y(), sphere ? d.z() : 0.0);
      const double a = radial_d.length2();
      const double b = radial_o.dot(radial_d);
      const double c = radial_o.length2() - half_size.x() * half_size.x();
      if (a > 0.0) {
        const double disc = b * b - a * c;
        if (disc < 0.0) {return kMiss;}
        const double root = std::sqrt(disc);
        interval.clip((-b - root) / a, (-b + root) / a);
      } else if (c > 0.0) {
        return kMiss;
      }
      if (sphere) {return interval.firstSurface(near, far);}
    }

    const int first_axis = type == urdf::Geometry::BOX ? 0 : 2;
    for (int i = first_axis; i < 3; ++i) {
      if (d[i] != 0.0) {
        interval.clip((-half_size[i] - o[i]) / d[i], (half_size[i] - o[i]) / d[i]);
      } else if (std::abs(o[i]) > half_size[i]) {
        return kMiss;
      }
    }
    return interval.firstSurface(near, far);
  }

  int type;
  tf2::Transform link_T_visual;
  tf2::Transform visual_T_frame = tf2::Transform::getIdentity();
  tf2::Vector3 local_center{0, 0, 0}, center{0, 0, 0}, half_size{0, 0, 0};
  double radius;
  // Bullet borrows the triangle data. Destroy the BVH before its mesh.
  std::unique_ptr<btTriangleMesh> triangles;
  std::unique_ptr<btBvhTriangleMeshShape> bvh;
};
}  // namespace

struct VisualRayModel::Impl
{
  std::vector<std::string> names;
  std::vector<std::vector<Visual>> links;
};

VisualRayModel::VisualRayModel(const UrdfModelSource & source) : impl_(new Impl)
{
  const auto model = parseUrdfModel(source.robot_description);
  for (const auto & selected : resolveUrdfLinkExpansions(model, source)) {
    const auto link = model.getLink(selected.first);
    if (!link) {throw std::runtime_error("Missing URDF visual link '" + selected.first + "'");}
    std::vector<Visual> visuals;
    for (const auto & entry : link->visual_array) {
      if (entry && entry->geometry) {visuals.emplace_back(*entry);}
    }
    if (visuals.empty() && link->visual && link->visual->geometry) {
      visuals.emplace_back(*link->visual);
    }
    if (visuals.empty()) {continue;}
    impl_->names.push_back(link->name);
    impl_->links.push_back(std::move(visuals));
    setLinkPose(impl_->links.size() - 1, tf2::Transform::getIdentity());
  }
  if (impl_->links.empty()) {throw std::runtime_error("Selected URDF links have no visual geometry");}
}

std::unique_ptr<VisualRayModel> buildVisualRayModel(const UrdfModelSource & source)
{
  return std::unique_ptr<VisualRayModel>(new VisualRayModel(source));
}

VisualRayModel::~VisualRayModel() = default;
const std::vector<std::string> & VisualRayModel::linkNames() const {return impl_->names;}

void VisualRayModel::setLinkPose(std::size_t index, const tf2::Transform & frame_T_link)
{
  for (auto & visual : impl_->links.at(index)) {visual.setPose(frame_T_link);}
}

double VisualRayModel::maximumRange(const tf2::Vector3 & origin) const
{
  double farthest = 0.0;
  for (const auto & link : impl_->links) {
    for (const auto & visual : link) {
      farthest = std::max(farthest, origin.distance(visual.center) + visual.radius);
    }
  }
  return farthest;
}

bool VisualRayModel::mayContainSurface(const tf2::Vector3 & point, double tolerance) const
{
  const double tolerance_squared = tolerance * tolerance;
  for (const auto & link : impl_->links) {
    for (const auto & visual : link) {
      const double reach = visual.radius + tolerance;
      if (point.distance2(visual.center) > reach * reach + 1e-12) {continue;}
      // Distance to the nearest point of the posed local AABB. The mesh can
      // occupy only part of this box, so the caller must still test its triangles.
      const auto offset = visual.visual_T_frame * point - visual.local_center;
      double distance_squared = 0.0;
      for (int i = 0; i < 3; ++i) {
        const double gap = std::max(0.0, std::abs(offset[i]) - visual.half_size[i]);
        distance_squared += gap * gap;
      }
      if (distance_squared <= tolerance_squared + 1e-12) {return true;}
    }
  }
  return false;
}

double VisualRayModel::firstHit(const tf2::Vector3 & origin, const tf2::Vector3 & direction,
  double min_range, double max_range) const
{
  double nearest = kMiss;
  if (min_range > max_range) {return nearest;}
  for (const auto & link : impl_->links) {
    for (const auto & visual : link) {
      nearest = std::min(nearest, visual.firstHit(origin, direction, min_range, std::min(nearest, max_range)));
    }
  }
  return nearest;
}
}  // namespace robot_self_filter_model
