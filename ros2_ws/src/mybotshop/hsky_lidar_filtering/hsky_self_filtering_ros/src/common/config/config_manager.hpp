// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#pragma once

#include <cstddef>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "common/config/frontend_configs.hpp"
#include "hsky_self_filtering_core/model/model_source.h"
#include "hsky_self_filtering_core/algorithms/filter_config.h"

namespace robot_self_filter_ros
{

/// Typed ROS settings consumed by node construction.
/// ConfigManager validates these settings before Core or ROS consumers receive them.
struct LoadedParameters
{
  explicit LoadedParameters(robot_self_filter_model::ModelSource source)
  : model_source(std::move(source)) {}

  FrontendRuntimeConfig runtime_config;
  PointCloudFrontendConfig pointcloud_config;
  LaserScanFrontendConfig laser_scan_config;
  robot_self_filter_pipeline::FilterConfig filter_config;
  robot_self_filter_model::ModelSource model_source;
};

/**
 * \brief Loads typed startup settings in one declaration/read/normalization pass.
 *
 * Unknown and inactive-model overrides are rejected before use. Dynamic model
 * name lists are declared before their leaf parameters; normalized values are
 * written back once so ROS introspection matches the settings returned here.
 * The manager remains alive with the node and rejects later configuration
 * changes, because consumers use fixed startup settings.
 */
class ConfigManager
{
public:
  explicit ConfigManager(
    rclcpp::Node & node,
    FrontendKind frontend_kind = FrontendKind::PointCloud)
  : node_(node), frontend_kind_(frontend_kind) {}

  LoadedParameters loadParameters();

private:
  void rejectUnknownOverrides() const;
  void rejectIncompatibleModelOverrides(const std::string & model_source) const;
  robot_self_filter_geometry::GeometryExpansion loadDefaultGeometryExpansion(
    bool used_by_model) const;
  robot_self_filter_model::LinkExpansions loadLinkExpansions(
    const robot_self_filter_geometry::GeometryExpansion & defaults) const;
  robot_self_filter_model::FrameAttachedBoxModelSource loadFrameAttachedBoxModelSource(
    const std::string & default_frame,
    bool require_boxes,
    std::vector<rclcpp::Parameter> & canonical_parameters) const;

  static void writeParameters(
    rclcpp::Node & node,
    const std::vector<rclcpp::Parameter> & parameters,
    const std::string & context);

  static void validateScalar(const std::string & name, double value, bool allow_zero);
  static void validateRequiredString(const std::string & name, const std::string & value);
  static void validateVector(
    const std::string & name,
    const std::vector<double> & value,
    std::size_t expected_size,
    bool allow_zero);
  static void validateLinkNames(const std::vector<std::string> & input);
  static void validateFrameAttachedBoxNames(const std::vector<std::string> & input);

  rclcpp::Node & node_;
  FrontendKind frontend_kind_;
  rclcpp::Node::OnSetParametersCallbackHandle::SharedPtr parameter_guard_;
};

}  // namespace robot_self_filter_ros
