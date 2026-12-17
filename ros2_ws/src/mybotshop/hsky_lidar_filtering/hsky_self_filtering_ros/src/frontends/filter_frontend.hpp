// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#pragma once

#include <memory>
#include <string>

#include "common/config/frontend_configs.hpp"
#include "hsky_self_filtering_core/model/collision_body.h"

namespace robot_self_filter_ros
{

struct LoadedParameters;
class SelfFilterNodeHost;

/// Static ROS identity and parameter schema selected by an executable.
struct FrontendDescriptor
{
  FrontendKind kind = FrontendKind::PointCloud;
  std::string default_node_name;
  std::string hardware_id;
  std::string diagnostic_task;
};

/**
 * \brief Type-erased ROS message frontend owned by SelfFilterNodeHost.
 *
 * The frontend owns its frame adapter, subscriptions, output publishers,
 * callbacks, and all message-specific policy.  It borrows its owning host for
 * its complete lifetime.  start() is called exactly once during host
 * construction; the LoadedParameters reference is valid only for that call.
 */
class FilterFrontend
{
public:
  virtual ~FilterFrontend() = default;

  virtual const FrontendDescriptor & descriptor() const = 0;

  virtual void start(
    SelfFilterNodeHost & host,
    const LoadedParameters & parameters,
    robot_self_filter_model::CollisionBodies collision_bodies) = 0;
};

/// Creates the private PointCloud2 message frontend hosted by SelfFilterNodeHost.
std::unique_ptr<FilterFrontend> makePointCloudFrontend();

/// Creates the private LaserScan message frontend hosted by SelfFilterNodeHost.
std::unique_ptr<FilterFrontend> makeLaserScanFrontend();

}  // namespace robot_self_filter_ros
