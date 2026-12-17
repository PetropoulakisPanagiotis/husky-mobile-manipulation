// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#include "common/config/config_manager.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <limits>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include <rcl_interfaces/msg/set_parameters_result.hpp>

namespace robot_self_filter_ros
{
namespace
{

// String/schema helpers
std::string lowercaseCopy(std::string value)
{
  std::transform(
    value.begin(),
    value.end(),
    value.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});
  return value;
}

std::string canonicalFrameId(
  const std::string & parameter_name,
  std::string value,
  bool allow_empty = false)
{
  while (!value.empty() && value.front() == '/') {
    value.erase(value.begin());
  }
  if (value.empty()) {
    if (allow_empty) {
      return value;
    }
    throw std::runtime_error(
            "Invalid parameter '" + parameter_name + "': frame ID must be non-empty");
  }
  if (value.back() == '/' || value.find("//") != std::string::npos ||
    std::any_of(
      value.begin(), value.end(), [](unsigned char character) {
        return std::isspace(character) != 0;
      }))
  {
    throw std::runtime_error(
            "Invalid parameter '" + parameter_name + "': malformed frame ID '" + value + "'");
  }
  return value;
}

bool isKnownCommonParameterName(const std::string & name)
{
  static const std::unordered_set<std::string> kKnownParameters{
    "use_sim_time",
    "robot_description",
    "model.source",
    "model.urdf.auto_discover_collision_links",
    "model.urdf.include_links",
    "model.urdf.optional_include_links",
    "model.urdf.exclude_links",
    "mask.mode",
    "sensor_frame",
    "publish_markers",
    "marker_topic",
    "invert",
    "min_sensor_dist",
    "default_generic_scale",
    "default_generic_padding",
    "default_box_scale",
    "default_box_padding",
    "default_cylinder_scale",
    "default_cylinder_padding",
    "links.names",
    "attached_boxes.names",
    "filter_frame",
    "tf_timeout_sec",
    "max_input_age_sec",
    "max_future_skew_sec",
    "output_timeout_sec",
  };
  return kKnownParameters.find(name) != kKnownParameters.end();
}

bool isKnownPointCloudParameterName(const std::string & name)
{
  static const std::unordered_set<std::string> kKnownParameters{
    "input_topic",
    "point_type",
    "output_topic",
    "self_only_output_topic",
    "visual_surface.range_tolerance_m",
    "visual_surface.min_range_m",
    "visual_surface.cubemap_face_pixels",
    "downsampling.enabled",
    "downsampling.leaf_size",
    "downsampling.min_points",
    "verbose",
    "keep_organized",
    "zero_for_removed_points",
  };
  return kKnownParameters.find(name) != kKnownParameters.end();
}

bool isKnownLaserScanParameterName(const std::string & name)
{
  static const std::unordered_set<std::string> kKnownParameters{
    "input_topic",
    "output_scan_topic",
    "output_cloud_topic",
    "laser_geometry.motion_compensation_enabled", "laser_geometry.fixed_frame",
  };
  return kKnownParameters.find(name) != kKnownParameters.end();
}

bool isKnownDynamicParameterName(const std::string & name)
{
  static const std::regex kLinkPattern(
    "^links\\.[^.]+\\.(generic_scale|generic_padding|box_scale|box_padding|cylinder_scale|cylinder_padding)$");
  static const std::regex kFrameAttachedBoxPattern(
    "^attached_boxes\\.[^.]+\\.(frame_id|min|max)$");
  return std::regex_match(name, kLinkPattern) || std::regex_match(name, kFrameAttachedBoxPattern);
}

bool isDynamicLinkParameterName(const std::string & name)
{
  static const std::regex kPattern(
    "^links\\.[^.]+\\.(generic_scale|generic_padding|box_scale|box_padding|cylinder_scale|cylinder_padding)$");
  return std::regex_match(name, kPattern);
}

bool isDynamicFrameAttachedBoxParameterName(const std::string & name)
{
  static const std::regex kPattern("^attached_boxes\\.[^.]+\\.(frame_id|min|max)$");
  return std::regex_match(name, kPattern);
}

std::string linkNameFromDynamicParameterName(const std::string & name)
{
  static const std::regex kDynamicPattern(
    "^links\\.([^.]+)\\.(generic_scale|generic_padding|box_scale|box_padding|cylinder_scale|cylinder_padding)$");
  std::smatch match;
  if (!std::regex_match(name, match, kDynamicPattern) || match.size() < 2) {
    throw std::runtime_error("Internal error: failed to extract link name from '" + name + "'");
  }
  return match[1].str();
}

std::string linkParameterKey(const std::string & link_name, const std::string & suffix)
{
  return "links." + link_name + "." + suffix;
}

std::string attachedBoxNameFromDynamicParameterName(const std::string & name)
{
  static const std::regex kPattern("^attached_boxes\\.([^.]+)\\.(frame_id|min|max)$");
  std::smatch match;
  if (!std::regex_match(name, match, kPattern) || match.size() < 2) {
    throw std::runtime_error(
            "Internal error: failed to extract attached box name from '" + name +
            "'");
  }
  return match[1].str();
}

std::string attachedBoxParameterKey(
  const std::string & box_name,
  const std::string & suffix)
{
  return "attached_boxes." + box_name + "." + suffix;
}

// Parameter value codecs
PointType pointTypeFromParameterValue(const std::string & value)
{
  const std::string type = lowercaseCopy(value);

  if (type == "xyz") {
    return PointType::XYZ;
  }
  if (type == "xyzrgb") {
    return PointType::XYZRGB;
  }
  if (type == "xyzir") {
    return PointType::XYZIR;
  }
  if (type == "ouster") {
    return PointType::OUSTER;
  }
  if (type == "hesai") {
    return PointType::HESAI;
  }
  if (type == "robosense") {
    return PointType::ROBOSENSE;
  }
  if (type == "pandar") {
    return PointType::PANDAR;
  }

  throw std::runtime_error("Invalid parameter 'point_type': unknown value '" + value + "'");
}

// Container conversion helper
template<std::size_t N>
std::vector<double> vectorFromArray(const std::array<double, N> & value)
{
  return std::vector<double>(value.begin(), value.end());
}

}  // namespace

LoadedParameters ConfigManager::loadParameters()
{
  if (frontend_kind_ != FrontendKind::PointCloud &&
    frontend_kind_ != FrontendKind::LaserScan)
  {
    throw std::invalid_argument("ConfigManager received an invalid frontend kind");
  }
  rejectUnknownOverrides();

  FrontendRuntimeConfig runtime_config;
  if (frontend_kind_ == FrontendKind::LaserScan) {
    runtime_config.publish_markers = true;
    runtime_config.marker_topic = "self_filter/collision_shapes";
  }
  robot_self_filter_pipeline::FilterConfig filter_config;
  PointCloudFrontendConfig pointcloud_config;
  LaserScanFrontendConfig laser_scan_config;
  std::vector<rclcpp::Parameter> canonical_parameters;

  // Select the model before declaring its dynamic link/box parameters.
  const auto raw_model_source = node_.declare_parameter<std::string>(
    "model.source", frontend_kind_ == FrontendKind::LaserScan ? "attached_box" : "urdf");
  const auto model_source = lowercaseCopy(raw_model_source);
  if (model_source != "urdf" && model_source != "attached_box") {
    throw std::runtime_error("Invalid parameter 'model.source': expected urdf or attached_box");
  }
  rejectIncompatibleModelOverrides(model_source);
  canonical_parameters.emplace_back("model.source", model_source);

  robot_self_filter_model::UrdfModelSource urdf_source;
  urdf_source.robot_description = node_.declare_parameter<std::string>("robot_description", "");
  urdf_source.auto_discover_collision_links =
    node_.declare_parameter<bool>("model.urdf.auto_discover_collision_links", true);
  urdf_source.include_links = node_.declare_parameter<std::vector<std::string>>(
    "model.urdf.include_links", std::vector<std::string>{});
  urdf_source.optional_include_links = node_.declare_parameter<std::vector<std::string>>(
    "model.urdf.optional_include_links", std::vector<std::string>{});
  urdf_source.exclude_links = node_.declare_parameter<std::vector<std::string>>(
    "model.urdf.exclude_links", std::vector<std::string>{});
  if (model_source == "urdf") {
    validateRequiredString("robot_description", urdf_source.robot_description);
    if (!urdf_source.auto_discover_collision_links && urdf_source.include_links.empty()) {
      throw std::runtime_error(
              "model.urdf.include_links must not be empty when auto discovery is disabled");
    }
  }

  // Read each common ROS setting into the typed value that its consumer receives.
  const auto raw_filter_frame = node_.declare_parameter<std::string>(
    "filter_frame", runtime_config.filter_frame);
  runtime_config.filter_frame = canonicalFrameId("filter_frame", raw_filter_frame);
  if (runtime_config.filter_frame != raw_filter_frame) {
    canonical_parameters.emplace_back("filter_frame", runtime_config.filter_frame);
  }
  runtime_config.publish_markers = node_.declare_parameter<bool>(
    "publish_markers", runtime_config.publish_markers);
  runtime_config.marker_topic = node_.declare_parameter<std::string>(
    "marker_topic", runtime_config.marker_topic);
  if (runtime_config.publish_markers) {
    validateRequiredString("marker_topic", runtime_config.marker_topic);
  }
  const double timeout_sec = node_.declare_parameter<double>(
    "tf_timeout_sec", std::chrono::duration<double>(runtime_config.tf_timeout).count());
  validateScalar("tf_timeout_sec", timeout_sec, true);
  const double timeout_ns = timeout_sec * 1e9;
  // Check before converting to the integer representation used by both TF clients.
  // INT64_MAX rounds up in double, so the upper comparison must be exclusive.
  if (!std::isfinite(timeout_ns) ||
    timeout_ns >= static_cast<double>(std::numeric_limits<std::int64_t>::max()))
  {
    throw std::runtime_error("Invalid parameter 'tf_timeout_sec': exceeds nanosecond range");
  }
  runtime_config.tf_timeout = std::chrono::nanoseconds(static_cast<std::int64_t>(timeout_ns));
  const double effective_timeout_sec = std::chrono::duration<double>(runtime_config.tf_timeout).count();
  if (effective_timeout_sec != timeout_sec) {
    canonical_parameters.emplace_back("tf_timeout_sec", effective_timeout_sec);
  }
  runtime_config.max_input_age_sec = node_.declare_parameter<double>(
    "max_input_age_sec", runtime_config.max_input_age_sec);
  runtime_config.max_future_skew_sec = node_.declare_parameter<double>(
    "max_future_skew_sec", runtime_config.max_future_skew_sec);
  runtime_config.output_timeout_sec = node_.declare_parameter<double>(
    "output_timeout_sec", runtime_config.output_timeout_sec);
  validateScalar("max_input_age_sec", runtime_config.max_input_age_sec, true);
  validateScalar("max_future_skew_sec", runtime_config.max_future_skew_sec, true);
  validateScalar("output_timeout_sec", runtime_config.output_timeout_sec, false);

  const auto raw_mask_mode = node_.declare_parameter<std::string>("mask.mode", "containment");
  const auto mask_mode = lowercaseCopy(raw_mask_mode);
  if (mask_mode != "containment" && mask_mode != "intersection") {
    throw std::runtime_error("Invalid parameter 'mask.mode': expected containment or intersection");
  }
  filter_config.mode = mask_mode == "intersection" ?
    robot_self_filter_pipeline::FilterMode::Intersection :
    robot_self_filter_pipeline::FilterMode::Containment;
  canonical_parameters.emplace_back("mask.mode", mask_mode);
  const auto raw_sensor_frame = node_.declare_parameter<std::string>(
    "sensor_frame", filter_config.intersection.sensor_frame);
  filter_config.intersection.sensor_frame = canonicalFrameId("sensor_frame", raw_sensor_frame, true);
  if (filter_config.intersection.sensor_frame != raw_sensor_frame) {
    canonical_parameters.emplace_back("sensor_frame", filter_config.intersection.sensor_frame);
  }
  if (mask_mode == "intersection" && filter_config.intersection.sensor_frame.empty()) {
    throw std::runtime_error("mask.mode=intersection requires a non-empty sensor_frame");
  }
  filter_config.invert = node_.declare_parameter<bool>("invert", filter_config.invert);
  filter_config.intersection.min_sensor_dist = node_.declare_parameter<double>(
    "min_sensor_dist", filter_config.intersection.min_sensor_dist);
  if (mask_mode == "intersection") {
    validateScalar("min_sensor_dist", filter_config.intersection.min_sensor_dist, true);
  }
  // Only the selected message frontend declares and consumes its I/O settings.
  if (frontend_kind_ == FrontendKind::PointCloud) {
    const auto raw_point_type = node_.declare_parameter<std::string>(
      "point_type", pointTypeName(pointcloud_config.point_type));
    pointcloud_config.point_type = pointTypeFromParameterValue(raw_point_type);
    const std::string point_type = pointTypeName(pointcloud_config.point_type);
    if (point_type != raw_point_type) {
      canonical_parameters.emplace_back("point_type", point_type);
    }
    pointcloud_config.input_topic = node_.declare_parameter<std::string>(
      "input_topic", pointcloud_config.input_topic);
    pointcloud_config.downsampled_output_topic = node_.declare_parameter<std::string>(
      "output_topic", pointcloud_config.downsampled_output_topic);
    pointcloud_config.filtered_output_topic = node_.declare_parameter<std::string>(
      "self_only_output_topic", pointcloud_config.filtered_output_topic);
    validateRequiredString("input_topic", pointcloud_config.input_topic);
    validateRequiredString("output_topic", pointcloud_config.downsampled_output_topic);
    validateRequiredString("self_only_output_topic", pointcloud_config.filtered_output_topic);
    filter_config.visual_range_tolerance = node_.declare_parameter<double>(
      "visual_surface.range_tolerance_m", filter_config.visual_range_tolerance);
    filter_config.visual_min_range = node_.declare_parameter<double>(
      "visual_surface.min_range_m", filter_config.visual_min_range);
    const auto cubemap_pixels = node_.declare_parameter<std::int64_t>(
      "visual_surface.cubemap_face_pixels", 0);
    validateScalar("visual_surface.range_tolerance_m", filter_config.visual_range_tolerance, true);
    if (filter_config.visual_range_tolerance > 0.0) {
      if (model_source != "urdf" || mask_mode != "containment") {
        throw std::runtime_error(
                "visual_surface.range_tolerance_m requires a URDF containment model");
      }
      validateScalar("visual_surface.min_range_m", filter_config.visual_min_range, true);
      if (cubemap_pixels < 0 || cubemap_pixels > std::numeric_limits<int>::max()) {
        throw std::runtime_error(
                "Invalid visual_surface.cubemap_face_pixels: expected an integer in [0, INT_MAX]");
      }
      filter_config.visual_cubemap_face_pixels = static_cast<unsigned int>(cubemap_pixels);
    }
    pointcloud_config.verbose = node_.declare_parameter<bool>("verbose", pointcloud_config.verbose);
    pointcloud_config.downsampling_enabled = node_.declare_parameter<bool>(
      "downsampling.enabled", pointcloud_config.downsampling_enabled);
    pointcloud_config.downsampling_leaf_size = node_.declare_parameter<double>(
      "downsampling.leaf_size", pointcloud_config.downsampling_leaf_size);
    const auto min_points = node_.declare_parameter<std::int64_t>(
      "downsampling.min_points", static_cast<std::int64_t>(pointcloud_config.downsampling_min_points));
    if (pointcloud_config.downsampling_enabled) {
      validateScalar("downsampling.leaf_size", pointcloud_config.downsampling_leaf_size, false);
      if (min_points < 1 || min_points > std::numeric_limits<int>::max()) {
        throw std::runtime_error(
                "Invalid parameter 'downsampling.min_points': expected an integer in [1, INT_MAX]");
      }
      pointcloud_config.downsampling_min_points = static_cast<std::size_t>(min_points);
    }
    filter_config.keep_organized = node_.declare_parameter<bool>(
      "keep_organized", filter_config.keep_organized);
    filter_config.removed_point_policy = node_.declare_parameter<bool>(
      "zero_for_removed_points",
      filter_config.removed_point_policy == robot_self_filter_pipeline::RemovedPointPolicy::Zero) ?
      robot_self_filter_pipeline::RemovedPointPolicy::Zero :
      robot_self_filter_pipeline::RemovedPointPolicy::NaN;
  } else {
    laser_scan_config.input_topic = node_.declare_parameter<std::string>(
      "input_topic", laser_scan_config.input_topic);
    laser_scan_config.output_scan_topic = node_.declare_parameter<std::string>(
      "output_scan_topic", laser_scan_config.output_scan_topic);
    laser_scan_config.output_cloud_topic = node_.declare_parameter<std::string>(
      "output_cloud_topic", laser_scan_config.output_cloud_topic);
    validateRequiredString("input_topic", laser_scan_config.input_topic);
    validateRequiredString("output_scan_topic", laser_scan_config.output_scan_topic);
    validateRequiredString("output_cloud_topic", laser_scan_config.output_cloud_topic);
    laser_scan_config.motion_compensation_enabled = node_.declare_parameter<bool>(
      "laser_geometry.motion_compensation_enabled", laser_scan_config.motion_compensation_enabled);
    const auto raw_fixed_frame = node_.declare_parameter<std::string>(
      "laser_geometry.fixed_frame", laser_scan_config.fixed_frame);
    laser_scan_config.fixed_frame = canonicalFrameId(
      "laser_geometry.fixed_frame", raw_fixed_frame, true);
    if (laser_scan_config.fixed_frame != raw_fixed_frame) {
      canonical_parameters.emplace_back("laser_geometry.fixed_frame", laser_scan_config.fixed_frame);
    }
    if (laser_scan_config.motion_compensation_enabled &&
      (laser_scan_config.fixed_frame.empty() ||
      laser_scan_config.fixed_frame == runtime_config.filter_frame))
    {
      throw std::runtime_error("Motion compensation requires a distinct fixed_frame");
    }
    filter_config.keep_organized = false;
    filter_config.removed_point_policy = robot_self_filter_pipeline::RemovedPointPolicy::NaN;
  }

  // Dynamic model leaves are declared after their name lists and read only once.
  const auto default_expansion = loadDefaultGeometryExpansion(model_source == "urdf");
  if (model_source == "urdf") {
    urdf_source.default_expansion = default_expansion;
    urdf_source.link_expansions = loadLinkExpansions(default_expansion);
  }
  auto box_source = loadFrameAttachedBoxModelSource(
    runtime_config.filter_frame, model_source == "attached_box", canonical_parameters);
  if (model_source == "urdf") {
    urdf_source.attached_boxes = std::move(box_source.boxes);
  }
  writeParameters(node_, canonical_parameters, "parameter canonicalization");

  // Consumers keep startup copies. Freeze only our declared settings after
  // normalization; ROS clock and other components retain their own policies.
  std::unordered_map<std::string, rclcpp::ParameterValue> startup_values;
  for (const auto & name : node_.list_parameters({}, 0).names) {
    const bool frontend_parameter = frontend_kind_ == FrontendKind::PointCloud ?
      isKnownPointCloudParameterName(name) : isKnownLaserScanParameterName(name);
    if (name != "use_sim_time" &&
      (isKnownCommonParameterName(name) || frontend_parameter || isKnownDynamicParameterName(name)))
    {
      startup_values.emplace(name, node_.get_parameter(name).get_parameter_value());
    }
  }
  parameter_guard_ = node_.add_on_set_parameters_callback(
    [startup_values = std::move(startup_values)](const std::vector<rclcpp::Parameter> & updates) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;
      for (const auto & parameter : updates) {
        const auto entry = startup_values.find(parameter.get_name());
        if (entry != startup_values.end() &&
          parameter.get_parameter_value() != entry->second)
        {
          result.successful = false;
          result.reason = "Parameter '" + parameter.get_name() +
            "' is fixed at startup; restart the filter to change it";
          break;
        }
      }
      return result;
    });

  LoadedParameters parameters(model_source == "urdf" ?
    robot_self_filter_model::ModelSource(std::move(urdf_source)) :
    robot_self_filter_model::ModelSource(std::move(box_source)));
  parameters.runtime_config = std::move(runtime_config);
  parameters.filter_config = std::move(filter_config);
  parameters.pointcloud_config = std::move(pointcloud_config);
  parameters.laser_scan_config = std::move(laser_scan_config);
  return parameters;
}

void ConfigManager::rejectUnknownOverrides() const
{
  const auto & overrides = node_.get_node_parameters_interface()->get_parameter_overrides();
  for (const auto & entry : overrides) {
    const bool known_common = isKnownCommonParameterName(entry.first);
    const bool known_frontend = frontend_kind_ == FrontendKind::PointCloud ?
      isKnownPointCloudParameterName(entry.first) :
      isKnownLaserScanParameterName(entry.first);
    if (known_common || known_frontend || isKnownDynamicParameterName(entry.first)) {
      continue;
    }
    throw std::runtime_error("Unsupported parameter override '" + entry.first + "'");
  }
}

void ConfigManager::rejectIncompatibleModelOverrides(const std::string & model_source) const
{
  const auto & overrides = node_.get_node_parameters_interface()->get_parameter_overrides();
  for (const auto & entry : overrides) {
    const std::string & name = entry.first;
    if (model_source == "attached_box" &&
      (name.compare(0, 11, "model.urdf.") == 0 || name == "links.names" ||
      isDynamicLinkParameterName(name) || name.compare(0, 8, "default_") == 0))
    {
      throw std::runtime_error(
              "Parameter override '" + name +
              "' is incompatible with model.source='attached_box'");
    }
  }
}

robot_self_filter_geometry::GeometryExpansion ConfigManager::loadDefaultGeometryExpansion(
  const bool used_by_model) const
{
  robot_self_filter_geometry::GeometryExpansion expansion;
  expansion.generic_scale = node_.declare_parameter<double>(
    "default_generic_scale", expansion.generic_scale);
  expansion.generic_padding = node_.declare_parameter<double>(
    "default_generic_padding", expansion.generic_padding);
  const auto box_scale = node_.declare_parameter<std::vector<double>>(
    "default_box_scale", vectorFromArray(expansion.box_scale));
  const auto box_padding = node_.declare_parameter<std::vector<double>>(
    "default_box_padding", vectorFromArray(expansion.box_padding));
  const auto cylinder_scale = node_.declare_parameter<std::vector<double>>(
    "default_cylinder_scale", vectorFromArray(expansion.cylinder_scale));
  const auto cylinder_padding = node_.declare_parameter<std::vector<double>>(
    "default_cylinder_padding", vectorFromArray(expansion.cylinder_padding));
  if (used_by_model) {
    validateScalar("default_generic_scale", expansion.generic_scale, false);
    validateScalar("default_generic_padding", expansion.generic_padding, true);
    validateVector("default_box_scale", box_scale, 3, false);
    validateVector("default_box_padding", box_padding, 3, true);
    validateVector("default_cylinder_scale", cylinder_scale, 2, false);
    validateVector("default_cylinder_padding", cylinder_padding, 2, true);
  }
  // Inactive-model overrides were rejected above, so these vectors are either
  // validated URDF settings or the fixed-size defaults retained for ROS introspection.
  std::copy_n(box_scale.begin(), expansion.box_scale.size(), expansion.box_scale.begin());
  std::copy_n(box_padding.begin(), expansion.box_padding.size(), expansion.box_padding.begin());
  std::copy_n(cylinder_scale.begin(), expansion.cylinder_scale.size(), expansion.cylinder_scale.begin());
  std::copy_n(cylinder_padding.begin(), expansion.cylinder_padding.size(), expansion.cylinder_padding.begin());
  return expansion;
}

robot_self_filter_model::LinkExpansions ConfigManager::loadLinkExpansions(
  const robot_self_filter_geometry::GeometryExpansion & defaults) const
{
  const auto link_names = node_.declare_parameter<std::vector<std::string>>(
    "links.names", std::vector<std::string>{});
  validateLinkNames(link_names);
  const auto & overrides = node_.get_node_parameters_interface()->get_parameter_overrides();
  const std::unordered_set<std::string> known_links(link_names.begin(), link_names.end());
  for (const auto & entry : overrides) {
    if (isDynamicLinkParameterName(entry.first) &&
      known_links.find(linkNameFromDynamicParameterName(entry.first)) == known_links.end())
    {
      throw std::runtime_error(
              "Unsupported parameter override '" + entry.first +
              "': link is not listed in 'links.names'");
    }
  }

  robot_self_filter_model::LinkExpansions expansions;
  for (const auto & link_name : link_names) {
    const auto generic_scale_key = linkParameterKey(link_name, "generic_scale");
    const auto generic_padding_key = linkParameterKey(link_name, "generic_padding");
    const auto box_scale_key = linkParameterKey(link_name, "box_scale");
    const auto box_padding_key = linkParameterKey(link_name, "box_padding");
    const auto cylinder_scale_key = linkParameterKey(link_name, "cylinder_scale");
    const auto cylinder_padding_key = linkParameterKey(link_name, "cylinder_padding");
    robot_self_filter_geometry::GeometryExpansion expansion;
    expansion.generic_scale = node_.has_parameter(generic_scale_key) ?
      node_.get_parameter(generic_scale_key).as_double() :
      node_.declare_parameter<double>(generic_scale_key, defaults.generic_scale);
    expansion.generic_padding = node_.has_parameter(generic_padding_key) ?
      node_.get_parameter(generic_padding_key).as_double() :
      node_.declare_parameter<double>(generic_padding_key, defaults.generic_padding);
    const auto box_scale = node_.has_parameter(box_scale_key) ?
      node_.get_parameter(box_scale_key).as_double_array() :
      node_.declare_parameter<std::vector<double>>(box_scale_key, vectorFromArray(defaults.box_scale));
    const auto box_padding = node_.has_parameter(box_padding_key) ?
      node_.get_parameter(box_padding_key).as_double_array() :
      node_.declare_parameter<std::vector<double>>(box_padding_key, vectorFromArray(defaults.box_padding));
    const auto cylinder_scale = node_.has_parameter(cylinder_scale_key) ?
      node_.get_parameter(cylinder_scale_key).as_double_array() :
      node_.declare_parameter<std::vector<double>>(cylinder_scale_key, vectorFromArray(defaults.cylinder_scale));
    const auto cylinder_padding = node_.has_parameter(cylinder_padding_key) ?
      node_.get_parameter(cylinder_padding_key).as_double_array() :
      node_.declare_parameter<std::vector<double>>(cylinder_padding_key, vectorFromArray(defaults.cylinder_padding));

    // Validate each effective leaf once, including parameters declared by an
    // embedding node. Inheritance is expressed by the declaration defaults.
    validateScalar(generic_scale_key, expansion.generic_scale, false);
    validateScalar(generic_padding_key, expansion.generic_padding, true);
    validateVector(box_scale_key, box_scale, 3, false);
    validateVector(box_padding_key, box_padding, 3, true);
    validateVector(cylinder_scale_key, cylinder_scale, 2, false);
    validateVector(cylinder_padding_key, cylinder_padding, 2, true);
    std::copy_n(box_scale.begin(), expansion.box_scale.size(), expansion.box_scale.begin());
    std::copy_n(box_padding.begin(), expansion.box_padding.size(), expansion.box_padding.begin());
    std::copy_n(cylinder_scale.begin(), expansion.cylinder_scale.size(), expansion.cylinder_scale.begin());
    std::copy_n(cylinder_padding.begin(), expansion.cylinder_padding.size(), expansion.cylinder_padding.begin());
    expansions.emplace(link_name, std::move(expansion));
  }
  return expansions;
}

robot_self_filter_model::FrameAttachedBoxModelSource ConfigManager::loadFrameAttachedBoxModelSource(
  const std::string & default_frame,
  const bool require_boxes,
  std::vector<rclcpp::Parameter> & canonical_parameters) const
{
  const auto box_names = node_.declare_parameter<std::vector<std::string>>(
    "attached_boxes.names", std::vector<std::string>{});
  if (require_boxes || !box_names.empty()) {
    validateFrameAttachedBoxNames(box_names);
  }
  const auto & overrides = node_.get_node_parameters_interface()->get_parameter_overrides();
  const std::unordered_set<std::string> known_boxes(box_names.begin(), box_names.end());
  for (const auto & entry : overrides) {
    if (isDynamicFrameAttachedBoxParameterName(entry.first) &&
      known_boxes.find(attachedBoxNameFromDynamicParameterName(entry.first)) == known_boxes.end())
    {
      throw std::runtime_error(
              "Unsupported parameter override '" + entry.first +
              "': box is not listed in 'attached_boxes.names'");
    }
  }

  robot_self_filter_model::FrameAttachedBoxModelSource source;
  source.boxes.reserve(box_names.size());
  for (const auto & name : box_names) {
    const auto frame_key = attachedBoxParameterKey(name, "frame_id");
    const auto min_key = attachedBoxParameterKey(name, "min");
    const auto max_key = attachedBoxParameterKey(name, "max");
    const auto raw_frame = node_.declare_parameter<std::string>(frame_key, default_frame);
    const auto min = node_.declare_parameter<std::vector<double>>(min_key, {0.0, 0.0, 0.0});
    const auto max = node_.declare_parameter<std::vector<double>>(max_key, {1.0, 1.0, 1.0});
    robot_self_filter_model::FrameAttachedBox box;
    box.name = name;
    box.frame_id = canonicalFrameId(frame_key, raw_frame);
    if (box.frame_id != raw_frame) {
      canonical_parameters.emplace_back(frame_key, box.frame_id);
    }
    if (min.size() != 3U || max.size() != 3U) {
      throw std::runtime_error("Invalid attached box '" + name +
              "': min/max must each contain three values");
    }
    for (std::size_t axis = 0; axis < 3U; ++axis) {
      if (!std::isfinite(min[axis]) || !std::isfinite(max[axis]) || min[axis] >= max[axis]) {
        throw std::runtime_error("Invalid attached box '" + name +
                "': min/max must be finite and strictly increasing on each axis");
      }
    }
    std::copy(min.begin(), min.end(), box.min.begin());
    std::copy(max.begin(), max.end(), box.max.begin());
    source.boxes.push_back(std::move(box));
  }
  return source;
}

void ConfigManager::writeParameters(
  rclcpp::Node & node,
  const std::vector<rclcpp::Parameter> & parameters,
  const std::string & context)
{
  if (parameters.empty()) {return;}
  const auto results = node.set_parameters(parameters);
  for (std::size_t index = 0; index < results.size(); ++index) {
    if (!results[index].successful) {
      throw std::runtime_error(
              "Failed to write canonical parameter '" + parameters[index].get_name() +
              "' during " + context + ": " + results[index].reason);
    }
  }
}

void ConfigManager::validateRequiredString(const std::string & name, const std::string & value)
{
  if (!value.empty()) {
    return;
  }
  throw std::runtime_error("Invalid parameter '" + name + "': value must be non-empty");
}

void ConfigManager::validateScalar(const std::string & name, double value, bool allow_zero)
{
  const bool finite = std::isfinite(value);
  const bool valid = allow_zero ? (value >= 0.0) : (value > 0.0);
  if (finite && valid) {
    return;
  }

  std::ostringstream details;
  details << "value " << value << " violates " << (allow_zero ? ">= 0" : "> 0")
          << " finite constraint";
  throw std::runtime_error("Invalid parameter '" + name + "': " + details.str());
}

void ConfigManager::validateVector(
  const std::string & name,
  const std::vector<double> & value,
  std::size_t expected_size,
  bool allow_zero)
{
  if (value.size() != expected_size) {
    std::ostringstream details;
    details << "value must have " << expected_size << " elements, got " << value.size();
    throw std::runtime_error("Invalid parameter '" + name + "': " + details.str());
  }

  for (double element : value) {
    const bool finite = std::isfinite(element);
    const bool valid = allow_zero ? (element >= 0.0) : (element > 0.0);
    if (!finite || !valid) {
      std::ostringstream details;
      details << "value contains invalid element " << element
              << " for " << (allow_zero ? ">= 0" : "> 0") << " finite constraint";
      throw std::runtime_error("Invalid parameter '" + name + "': " + details.str());
    }
  }
}

void ConfigManager::validateLinkNames(const std::vector<std::string> & input)
{
  std::unordered_set<std::string> seen;
  for (const auto & name : input) {
    if (name.empty()) {
      throw std::runtime_error(
              "Invalid parameter 'links.names': list contains an empty link name");
    }
    if (name.find('.') != std::string::npos) {
      throw std::runtime_error(
              "Invalid parameter 'links.names': link names must not contain dots");
    }
    if (!seen.insert(name).second) {
      throw std::runtime_error(
              "Invalid parameter 'links.names': duplicate link name '" + name + "'");
    }
  }
}

void ConfigManager::validateFrameAttachedBoxNames(const std::vector<std::string> & input)
{
  if (input.empty()) {
    throw std::runtime_error(
            "Invalid parameter 'attached_boxes.names': value must contain at least one box");
  }
  std::unordered_set<std::string> seen;
  for (const auto & name : input) {
    if (name.empty() || name.find('.') != std::string::npos) {
      throw std::runtime_error(
              "Invalid parameter 'attached_boxes.names': names must be non-empty and contain no dots");
    }
    if (!seen.insert(name).second) {
      throw std::runtime_error(
              "Invalid parameter 'attached_boxes.names': duplicate box name '" + name + "'");
    }
  }
}

}  // namespace robot_self_filter_ros
