#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/exceptions/exceptions.hpp>

#include "common/config/config_manager.hpp"
#include "frontends/filter_frontend.hpp"
#include "node/self_filter_node_host.hpp"
#include "hsky_self_filtering_core/model/collision_body.h"

namespace
{

using robot_self_filter_ros::LoadedParameters;
using robot_self_filter_ros::ConfigManager;
using robot_self_filter_ros::FrontendKind;

static_assert(
  !std::is_default_constructible<LoadedParameters>::value,
  "LoadedParameters must be constructed with an already-selected ModelSource");

TEST(PointType, ProvidesCanonicalNames)
{
  using robot_self_filter_ros::PointType;
  using robot_self_filter_ros::pointTypeName;

  EXPECT_STREQ(pointTypeName(PointType::XYZ), "xyz");
  EXPECT_STREQ(pointTypeName(PointType::XYZRGB), "xyzrgb");
  EXPECT_STREQ(pointTypeName(PointType::XYZIR), "xyzir");
  EXPECT_STREQ(pointTypeName(PointType::OUSTER), "ouster");
  EXPECT_STREQ(pointTypeName(PointType::HESAI), "hesai");
  EXPECT_STREQ(pointTypeName(PointType::ROBOSENSE), "robosense");
  EXPECT_STREQ(pointTypeName(PointType::PANDAR), "pandar");
  EXPECT_STREQ(pointTypeName(static_cast<PointType>(255)), "unknown");
}

const robot_self_filter_model::UrdfModelSource & urdfModelSource(
  const LoadedParameters & parameters)
{
  return boost::get<robot_self_filter_model::UrdfModelSource>(parameters.model_source);
}

const robot_self_filter_model::FrameAttachedBoxModelSource & attachedBoxModelSource(
  const LoadedParameters & parameters)
{
  return boost::get<robot_self_filter_model::FrameAttachedBoxModelSource>(parameters.model_source);
}

std::vector<rclcpp::Parameter> makeBaseOverrides()
{
  return {
    rclcpp::Parameter("robot_description", std::string("<robot name=\"test\"/>")),
    rclcpp::Parameter("links.names", std::vector<std::string>{"base_link"}),
  };
}

void expectVectorDoubleEq(
  const std::vector<double> & actual,
  const std::vector<double> & expected)
{
  ASSERT_EQ(actual.size(), expected.size());
  for (std::size_t i = 0; i < actual.size(); ++i) {
    EXPECT_DOUBLE_EQ(actual[i], expected[i]);
  }
}

template<std::size_t N>
void expectArrayDoubleEq(
  const std::array<double, N> & actual,
  const std::vector<double> & expected)
{
  ASSERT_EQ(actual.size(), expected.size());
  for (std::size_t i = 0; i < actual.size(); ++i) {
    EXPECT_DOUBLE_EQ(actual[i], expected[i]);
  }
}

void expectCommonRuntimeDefaults(
  const robot_self_filter_ros::FrontendRuntimeConfig & actual)
{
  EXPECT_EQ(actual.filter_frame, "base_footprint");
  EXPECT_EQ(actual.tf_timeout, std::chrono::milliseconds(100));
  EXPECT_DOUBLE_EQ(actual.max_input_age_sec, 0.5);
  EXPECT_DOUBLE_EQ(actual.max_future_skew_sec, 0.10);
  EXPECT_DOUBLE_EQ(actual.output_timeout_sec, 0.5);
}

class ConfigManagerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite()
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  std::shared_ptr<rclcpp::Node>
  makeNode(const std::vector<rclcpp::Parameter> & overrides = {})
  {
    static std::atomic<unsigned int> counter{0};

    rclcpp::NodeOptions options;
    options.automatically_declare_parameters_from_overrides(false);
    options.parameter_overrides(overrides);

    return std::make_shared<rclcpp::Node>(
      "config_manager_test_" + std::to_string(counter.fetch_add(1)),
      options);
  }

  LoadedParameters loadConfig(
    const std::shared_ptr<rclcpp::Node> & node,
    FrontendKind frontend_kind = FrontendKind::PointCloud)
  {
    ConfigManager manager(*node, frontend_kind);
    return manager.loadParameters();
  }

  void expectLoadThrows(
    const std::vector<rclcpp::Parameter> & overrides,
    const std::string & expected_fragment,
    FrontendKind frontend_kind = FrontendKind::PointCloud)
  {
    auto node = makeNode(overrides);
    ConfigManager manager(*node, frontend_kind);

    try {
      manager.loadParameters();
      FAIL() << "Expected loadParameters() to throw";
    } catch (const std::runtime_error & ex) {
      EXPECT_NE(
        std::string(ex.what()).find(expected_fragment),
        std::string::npos)
        << ex.what();
    }
  }
};

TEST_F(ConfigManagerTest, RejectsInvalidFrontendKind) {
  auto node = makeNode();
  ConfigManager manager(*node, static_cast<FrontendKind>(255));

  EXPECT_THROW(manager.loadParameters(), std::invalid_argument);
}

TEST_F(ConfigManagerTest, LoadsMinimalRequiredConfigWithLinks) {
  auto node = makeNode(makeBaseOverrides());
  const auto params = loadConfig(node);
  const auto & model_source = urdfModelSource(params);

  EXPECT_EQ(model_source.robot_description, "<robot name=\"test\"/>");
  EXPECT_STREQ(robot_self_filter_model::modelSourceName(params.model_source), "urdf");
  EXPECT_EQ(params.pointcloud_config.input_topic, "sensors/lidar/ouster/points_raw");
  EXPECT_EQ(params.pointcloud_config.downsampled_output_topic, "sensors/lidar/ouster/points_downsampled");
  EXPECT_EQ(
    params.pointcloud_config.filtered_output_topic,
    "sensors/lidar/ouster/points_self_filtered");
  expectCommonRuntimeDefaults(params.runtime_config);
  EXPECT_FALSE(params.runtime_config.publish_markers);
  EXPECT_EQ(params.runtime_config.marker_topic, "collision_shapes");
  EXPECT_FALSE(params.pointcloud_config.verbose);
  EXPECT_DOUBLE_EQ(params.filter_config.visual_range_tolerance, 0.0);
  EXPECT_TRUE(params.pointcloud_config.downsampling_enabled);
  EXPECT_DOUBLE_EQ(params.pointcloud_config.downsampling_leaf_size, 0.05);
  EXPECT_EQ(params.pointcloud_config.downsampling_min_points, 2U);
  EXPECT_EQ(params.pointcloud_config.point_type, robot_self_filter_ros::PointType::XYZ);
  ASSERT_EQ(model_source.link_expansions.size(), 1u);
  EXPECT_EQ(model_source.link_expansions.count("base_link"), 1u);

  double generic_scale = 0.0;
  ASSERT_TRUE(node->get_parameter("links.base_link.generic_scale", generic_scale));
  EXPECT_DOUBLE_EQ(generic_scale, 1.0);

  std::vector<double> box_scale;
  ASSERT_TRUE(node->get_parameter("links.base_link.box_scale", box_scale));
  expectVectorDoubleEq(box_scale, std::vector<double>{1.0, 1.0, 1.0});
}

TEST_F(
  ConfigManagerTest,
  ResolvesPerLinkInheritanceAndWritesBackDynamicVectors) {
  std::vector<rclcpp::Parameter> overrides = makeBaseOverrides();
  overrides.emplace_back("default_generic_scale", 1.25);
  overrides.emplace_back("default_generic_padding", 0.07);
  overrides.emplace_back(
    "default_box_scale",
    std::vector<double>{1.1, 1.2, 1.3});
  overrides.emplace_back(
    "default_box_padding",
    std::vector<double>{0.1, 0.2, 0.3});
  overrides.emplace_back(
    "default_cylinder_scale",
    std::vector<double>{1.4, 1.5});
  overrides.emplace_back(
    "default_cylinder_padding",
    std::vector<double>{0.4, 0.5});

  auto node = makeNode(overrides);
  const auto params = loadConfig(node);
  const auto & model_source = urdfModelSource(params);

  ASSERT_EQ(model_source.link_expansions.size(), 1u);
  ASSERT_EQ(model_source.link_expansions.count("base_link"), 1u);
  const auto & geometry = model_source.link_expansions.at("base_link");
  EXPECT_DOUBLE_EQ(geometry.generic_scale, 1.25);
  EXPECT_DOUBLE_EQ(geometry.generic_padding, 0.07);
  expectArrayDoubleEq(geometry.box_scale, std::vector<double>{1.1, 1.2, 1.3});
  expectArrayDoubleEq(
    geometry.box_padding,
    std::vector<double>{0.1, 0.2, 0.3});
  expectArrayDoubleEq(geometry.cylinder_scale, std::vector<double>{1.4, 1.5});
  expectArrayDoubleEq(
    geometry.cylinder_padding,
    std::vector<double>{0.4, 0.5});

  double raw_scale = 0.0;
  ASSERT_TRUE(node->get_parameter("links.base_link.generic_scale", raw_scale));
  EXPECT_DOUBLE_EQ(raw_scale, 1.25);

  std::vector<double> raw_box_scale;
  ASSERT_TRUE(node->get_parameter("links.base_link.box_scale", raw_box_scale));
  expectVectorDoubleEq(raw_box_scale, std::vector<double>{1.1, 1.2, 1.3});

  std::vector<double> raw_box_padding;
  ASSERT_TRUE(node->get_parameter("links.base_link.box_padding", raw_box_padding));
  expectVectorDoubleEq(raw_box_padding, std::vector<double>{0.1, 0.2, 0.3});

  std::vector<double> raw_cylinder_scale;
  ASSERT_TRUE(
    node->get_parameter(
      "links.base_link.cylinder_scale",
      raw_cylinder_scale));
  expectVectorDoubleEq(raw_cylinder_scale, std::vector<double>{1.4, 1.5});

  std::vector<double> raw_cylinder_padding;
  ASSERT_TRUE(
    node->get_parameter(
      "links.base_link.cylinder_padding",
      raw_cylinder_padding));
  expectVectorDoubleEq(raw_cylinder_padding, std::vector<double>{0.4, 0.5});

  std::vector<double> raw_default_box_scale;
  ASSERT_TRUE(node->get_parameter("default_box_scale", raw_default_box_scale));
  expectVectorDoubleEq(raw_default_box_scale, std::vector<double>{1.1, 1.2, 1.3});
}

TEST_F(ConfigManagerTest, AppliesExplicitPerLinkVectorOverrides) {
  auto overrides = makeBaseOverrides();
  overrides.emplace_back("default_box_scale", std::vector<double>{1.0, 1.0, 1.0});
  overrides.emplace_back("links.base_link.box_scale", std::vector<double>{2.0, 3.0, 4.0});
  overrides.emplace_back("links.base_link.box_padding", std::vector<double>{0.2, 0.3, 0.4});

  const auto params = loadConfig(makeNode(overrides));
  const auto & model_source = urdfModelSource(params);
  ASSERT_EQ(model_source.link_expansions.size(), 1u);
  ASSERT_EQ(model_source.link_expansions.count("base_link"), 1u);

  const auto & geometry = model_source.link_expansions.at("base_link");
  expectArrayDoubleEq(geometry.box_scale, std::vector<double>{2.0, 3.0, 4.0});
  expectArrayDoubleEq(geometry.box_padding, std::vector<double>{0.2, 0.3, 0.4});
}

TEST_F(ConfigManagerTest, CanonicalizesPointTypeToLowercaseAndMapsDerivedFilterSettings) {
  auto overrides = makeBaseOverrides();
  overrides.emplace_back("point_type", "XYZ");
  overrides.emplace_back("mask.mode", "intersection");
  overrides.emplace_back("sensor_frame", "laser");
  overrides.emplace_back("zero_for_removed_points", true);

  auto node = makeNode(overrides);
  const auto params = loadConfig(node);

  std::string point_type;
  ASSERT_TRUE(node->get_parameter("point_type", point_type));
  EXPECT_EQ(point_type, "xyz");

  EXPECT_EQ(params.pointcloud_config.point_type, robot_self_filter_ros::PointType::XYZ);
  EXPECT_EQ(params.filter_config.mode, robot_self_filter_pipeline::FilterMode::Intersection);
  EXPECT_EQ(
    params.filter_config.removed_point_policy,
    robot_self_filter_pipeline::RemovedPointPolicy::Zero);
  EXPECT_EQ(params.filter_config.intersection.sensor_frame, "laser");
}

TEST_F(ConfigManagerTest, LoadsVisualSurfaceSettingsForUrdfPointCloud) {
  auto overrides = makeBaseOverrides();
  overrides.emplace_back("visual_surface.range_tolerance_m", 0.05);
  overrides.emplace_back("visual_surface.min_range_m", 0.3);
  overrides.emplace_back("visual_surface.cubemap_face_pixels", 256);
  const auto config = loadConfig(makeNode(overrides)).filter_config;
  EXPECT_DOUBLE_EQ(config.visual_range_tolerance, 0.05);
  EXPECT_DOUBLE_EQ(config.visual_min_range, 0.3);
  EXPECT_EQ(config.visual_cubemap_face_pixels, 256u);
  overrides.emplace_back("mask.mode", "intersection");
  overrides.emplace_back("sensor_frame", "sensor");
  expectLoadThrows(overrides, "requires a URDF containment model");
}

TEST_F(ConfigManagerTest, RejectsNegativeVisualRangeAndActiveInvalidCubemapSize) {
  auto overrides = makeBaseOverrides();
  overrides.emplace_back("visual_surface.range_tolerance_m", -0.01);
  expectLoadThrows(overrides, "visual_surface.range_tolerance_m");
  overrides.back() = rclcpp::Parameter("visual_surface.range_tolerance_m", 0.05);
  overrides.emplace_back("visual_surface.cubemap_face_pixels", -1);
  expectLoadThrows(overrides, "visual_surface.cubemap_face_pixels");
}

TEST_F(ConfigManagerTest, RejectsEmptyRobotDescription) {
  expectLoadThrows(
    {rclcpp::Parameter("links.names", std::vector<std::string>{"base_link"})},
    "robot_description");
}

TEST_F(ConfigManagerTest, AllowsMissingLinksNamesForAutomaticDiscovery) {
  const auto params = loadConfig(
    makeNode(
    {
      rclcpp::Parameter("robot_description", std::string("<robot name=\"test\"/>")),
    }));
  const auto & model_source = urdfModelSource(params);
  EXPECT_TRUE(model_source.link_expansions.empty());
  EXPECT_TRUE(model_source.auto_discover_collision_links);
}

TEST_F(ConfigManagerTest, LoadsRequiredAndOptionalUrdfIncludeLinks) {
  auto overrides = makeBaseOverrides();
  overrides.emplace_back(
    "model.urdf.include_links",
    std::vector<std::string>{"arm_link2"});
  overrides.emplace_back(
    "model.urdf.optional_include_links",
    std::vector<std::string>{"wrist_camera_bracket_link", "wrist_camera_sensor_link"});

  const auto params = loadConfig(makeNode(overrides));
  const auto & model_source = urdfModelSource(params);

  EXPECT_EQ(
    model_source.include_links,
    (std::vector<std::string>{"arm_link2"}));
  EXPECT_EQ(
    model_source.optional_include_links,
    (std::vector<std::string>{"wrist_camera_bracket_link", "wrist_camera_sensor_link"}));
}

TEST_F(ConfigManagerTest, RejectsRepeatedLoading) {
  auto node = makeNode(makeBaseOverrides());
  ConfigManager manager(*node);
  manager.loadParameters();

  EXPECT_THROW(manager.loadParameters(), rclcpp::exceptions::ParameterAlreadyDeclaredException);
}

TEST_F(ConfigManagerTest, RejectsInvalidMinSensorDistWhenIntersectionIsEnabled) {
  auto overrides = makeBaseOverrides();
  overrides.emplace_back("mask.mode", std::string("intersection"));
  overrides.emplace_back("sensor_frame", std::string("sensor"));
  overrides.emplace_back("min_sensor_dist", -0.01);
  expectLoadThrows(overrides, "min_sensor_dist");
}

TEST_F(ConfigManagerTest, RejectsRemovedRadiusParameters) {
  for (const auto & removed : std::vector<rclcpp::Parameter>{
      rclcpp::Parameter("post_filter_radius_enable", false),
      rclcpp::Parameter("post_filter_radius", 0.08),
      rclcpp::Parameter("post_filter_min_neighbors", 2)}) {
    for (const auto frontend : {FrontendKind::PointCloud, FrontendKind::LaserScan}) {
      auto overrides = makeBaseOverrides();
      overrides.push_back(removed);
      expectLoadThrows(overrides, "Unsupported parameter override", frontend);
    }
  }
}

TEST_F(ConfigManagerTest, RejectsInvalidDefaultGenericScale) {
  auto overrides = makeBaseOverrides();
  overrides.emplace_back("default_generic_scale", 0.0);
  expectLoadThrows(overrides, "default_generic_scale");
}

TEST_F(ConfigManagerTest, RejectsInvalidDefaultBoxScale) {
  auto overrides = makeBaseOverrides();
  overrides.emplace_back("default_box_scale", std::vector<double>{1.0, 1.0});
  expectLoadThrows(overrides, "default_box_scale");
}

TEST_F(ConfigManagerTest, RejectsInvalidDefaultCylinderPadding) {
  auto overrides = makeBaseOverrides();
  overrides.emplace_back(
    "default_cylinder_padding",
    std::vector<double>{0.0, -0.1});
  expectLoadThrows(overrides, "default_cylinder_padding");
}

TEST_F(ConfigManagerTest, AllowsExplicitEmptyLinksNamesForAutomaticDiscovery) {
  const auto params = loadConfig(
    makeNode(
    {
      rclcpp::Parameter("robot_description", std::string("<robot name=\"test\"/>")),
      rclcpp::Parameter("links.names", std::vector<std::string>{}),
    }));
  EXPECT_TRUE(urdfModelSource(params).link_expansions.empty());
}

TEST_F(ConfigManagerTest, RejectsDuplicateLinkNames) {
  auto overrides = makeBaseOverrides();
  overrides.emplace_back(
    "links.names",
    std::vector<std::string>{"base_link", "base_link"});
  expectLoadThrows(overrides, "duplicate link name");
}

TEST_F(ConfigManagerTest, RejectsEmptyLinkNameEntry) {
  auto overrides = makeBaseOverrides();
  overrides.emplace_back(
    "links.names",
    std::vector<std::string>{"base_link", ""});
  expectLoadThrows(overrides, "links.names");
}

TEST_F(ConfigManagerTest, RejectsLinkNamesContainingDots) {
  auto overrides = makeBaseOverrides();
  overrides.emplace_back(
    "links.names",
    std::vector<std::string>{"base.link"});
  expectLoadThrows(overrides, "must not contain dots");
}

TEST_F(ConfigManagerTest, RejectsExplicitEmptyDynamicBoxScale) {
  auto overrides = makeBaseOverrides();
  overrides.emplace_back("default_box_scale", std::vector<double>{2.0, 3.0, 4.0});
  overrides.emplace_back("links.base_link.box_scale", std::vector<double>{});
  expectLoadThrows(overrides, "links.base_link.box_scale");
}

TEST_F(ConfigManagerTest, RejectsExplicitEmptyDynamicCylinderPadding) {
  auto overrides = makeBaseOverrides();
  overrides.emplace_back("default_cylinder_padding", std::vector<double>{0.2, 0.3});
  overrides.emplace_back(
    "links.base_link.cylinder_padding",
    std::vector<double>{});
  expectLoadThrows(overrides, "links.base_link.cylinder_padding");
}

TEST_F(ConfigManagerTest, RejectsInvalidDynamicScale) {
  auto overrides = makeBaseOverrides();
  overrides.emplace_back("default_generic_scale", 1.25);
  overrides.emplace_back("links.base_link.generic_scale", 0.0);
  expectLoadThrows(overrides, "links.base_link.generic_scale");
}

TEST_F(ConfigManagerTest, RejectsInvalidDynamicPadding) {
  auto overrides = makeBaseOverrides();
  overrides.emplace_back("default_generic_padding", 0.2);
  overrides.emplace_back("links.base_link.generic_padding", -0.1);
  expectLoadThrows(overrides, "links.base_link.generic_padding");
}

TEST_F(ConfigManagerTest, RejectsDynamicOverrideForUnknownLink) {
  auto overrides = makeBaseOverrides();
  overrides.emplace_back("links.other_link.generic_scale", 1.2);
  expectLoadThrows(overrides, "links.other_link.generic_scale");
}

TEST_F(ConfigManagerTest, RejectsLegacyParameterOverrideDuringLoading) {
  auto node = makeNode(
    {
      rclcpp::Parameter("robot_description", std::string("<robot name=\"test\"/>")),
      rclcpp::Parameter("links.names", std::vector<std::string>{"base_link"}),
      rclcpp::Parameter("filter.mode", std::string("intersection")),
    });

  ConfigManager manager(*node);
  EXPECT_THROW(manager.loadParameters(), std::runtime_error);
}

TEST_F(ConfigManagerTest, RejectsOldDefaultSphereParameterNames) {
  auto node = makeNode(
    {
      rclcpp::Parameter("robot_description", std::string("<robot name=\"test\"/>")),
      rclcpp::Parameter("links.names", std::vector<std::string>{"base_link"}),
      rclcpp::Parameter("default_sphere_scale", 1.2),
      rclcpp::Parameter("default_sphere_padding", 0.1),
    });
  ConfigManager manager(*node);

  try {
    manager.loadParameters();
    FAIL() << "Expected loadParameters() to throw";
  } catch (const std::runtime_error & ex) {
    const std::string message = ex.what();
    EXPECT_TRUE(
      message.find("default_sphere_scale") != std::string::npos ||
      message.find("default_sphere_padding") != std::string::npos)
      << ex.what();
  }
}

TEST_F(ConfigManagerTest, UsesExplicitContainmentModeWhenSensorFrameEmpty) {
  auto overrides = makeBaseOverrides();
  overrides.emplace_back("sensor_frame", "");

  const auto params = loadConfig(makeNode(overrides));
  EXPECT_EQ(params.filter_config.mode, robot_self_filter_pipeline::FilterMode::Containment);
}

TEST_F(ConfigManagerTest, UsesExplicitIntersectionModeWhenSensorFrameProvided) {
  auto overrides = makeBaseOverrides();
  overrides.emplace_back("mask.mode", "intersection");
  overrides.emplace_back("sensor_frame", "laser");

  const auto params = loadConfig(makeNode(overrides));
  EXPECT_EQ(params.filter_config.mode, robot_self_filter_pipeline::FilterMode::Intersection);
  EXPECT_EQ(params.filter_config.intersection.sensor_frame, "laser");
}

TEST_F(ConfigManagerTest, RejectsUnknownModelSource) {
  auto overrides = makeBaseOverrides();
  overrides.emplace_back("model.source", "mesh_file");
  expectLoadThrows(overrides, "model.source");
}

TEST_F(ConfigManagerTest, RejectsIntersectionModeWithoutSensorFrame) {
  auto overrides = makeBaseOverrides();
  overrides.emplace_back("mask.mode", "intersection");
  overrides.emplace_back("sensor_frame", "");
  expectLoadThrows(overrides, "sensor_frame");
}

TEST_F(ConfigManagerTest, LoadsFrameAttachedBoxesWithoutRobotDescription) {
  const auto params = loadConfig(
    makeNode(
    {
      rclcpp::Parameter("model.source", std::string("ATTACHED_BOX")),
      rclcpp::Parameter("attached_boxes.names", std::vector<std::string>{"vehicle"}),
      rclcpp::Parameter("attached_boxes.vehicle.frame_id", std::string("base_footprint")),
      rclcpp::Parameter("attached_boxes.vehicle.min", std::vector<double>{-1.0, -0.5, 0.0}),
      rclcpp::Parameter("attached_boxes.vehicle.max", std::vector<double>{1.0, 0.5, 0.4}),
    }));

  const auto & model_source = attachedBoxModelSource(params);
  ASSERT_EQ(model_source.boxes.size(), 1U);
  EXPECT_EQ(model_source.boxes.front().name, "vehicle");
  EXPECT_EQ(model_source.boxes.front().frame_id, "base_footprint");
  EXPECT_DOUBLE_EQ(model_source.boxes.front().min[0], -1.0);
  EXPECT_DOUBLE_EQ(model_source.boxes.front().max[2], 0.4);
  EXPECT_STREQ(robot_self_filter_model::modelSourceName(params.model_source), "attached_box");
}

TEST_F(ConfigManagerTest, FrameAttachedBoxModelAllowsUnusedRobotDescription) {
  auto node = makeNode(
    {
      rclcpp::Parameter("model.source", std::string("attached_box")),
      rclcpp::Parameter("robot_description", std::string("<robot name=\"unused\"/>")),
      rclcpp::Parameter("attached_boxes.names", std::vector<std::string>{"vehicle"}),
    });
  const auto params = loadConfig(node, FrontendKind::LaserScan);
  const auto & model_source = attachedBoxModelSource(params);

  EXPECT_STREQ(robot_self_filter_model::modelSourceName(params.model_source), "attached_box");
  ASSERT_EQ(model_source.boxes.size(), 1U);
  EXPECT_EQ(
    node->get_parameter("robot_description").as_string(),
    "<robot name=\"unused\"/>");
}

TEST_F(ConfigManagerTest, RejectsUrdfOverridesForFrameAttachedBoxModel) {
  expectLoadThrows(
    {
      rclcpp::Parameter("model.source", std::string("attached_box")),
      rclcpp::Parameter("attached_boxes.names", std::vector<std::string>{"vehicle"}),
      rclcpp::Parameter("model.urdf.include_links", std::vector<std::string>{"base_link"}),
    }, "incompatible");
}

TEST_F(ConfigManagerTest, LoadsExactFrameAttachedBoxesAlongsideUrdfModel) {
  auto overrides = makeBaseOverrides();
  overrides.emplace_back("attached_boxes.names", std::vector<std::string>{"vehicle"});
  overrides.emplace_back("attached_boxes.vehicle.min", std::vector<double>{-0.7, -0.4, 0.0});
  overrides.emplace_back("attached_boxes.vehicle.max", std::vector<double>{0.6, 0.4, 1.3});
  const auto params = loadConfig(makeNode(overrides));
  const auto & source = boost::get<robot_self_filter_model::UrdfModelSource>(params.model_source);
  ASSERT_EQ(source.attached_boxes.size(), 1U);
  EXPECT_DOUBLE_EQ(source.attached_boxes[0].min[0], -0.7);
}

TEST_F(ConfigManagerTest, RejectsFrameAttachedBoxBoundsBeforeModelConstruction) {
  for (const auto & invalid : std::vector<rclcpp::Parameter>{
      rclcpp::Parameter("attached_boxes.vehicle.min", std::vector<double>{1.0, 0.0, 0.0}),
      rclcpp::Parameter("attached_boxes.vehicle.min", std::vector<double>{0.0, 1.0, 0.0}),
      rclcpp::Parameter("attached_boxes.vehicle.min", std::vector<double>{0.0, 0.0, 1.0}),
      rclcpp::Parameter("attached_boxes.vehicle.min", std::vector<double>{0.0, 0.0,
        std::numeric_limits<double>::quiet_NaN()}),
      rclcpp::Parameter("attached_boxes.vehicle.max", std::vector<double>{1.0,
        std::numeric_limits<double>::infinity(), 1.0})}) {
    std::vector<rclcpp::Parameter> overrides{
      rclcpp::Parameter("model.source", std::string("attached_box")),
      rclcpp::Parameter("attached_boxes.names", std::vector<std::string>{"vehicle"})};
    overrides.push_back(invalid);
    expectLoadThrows(overrides, "min/max must be finite and strictly increasing");
  }
}

TEST_F(ConfigManagerTest, LoadsLaserScanWithFrameAttachedBoxesAndSharedFilterSettings) {
  const auto params = loadConfig(
    makeNode(
    {
      rclcpp::Parameter("model.source", std::string("ATTACHED_BOX")),
      rclcpp::Parameter("attached_boxes.names", std::vector<std::string>{"vehicle"}),
      rclcpp::Parameter("attached_boxes.vehicle.frame_id", std::string("base_footprint")),
      rclcpp::Parameter(
        "attached_boxes.vehicle.min", std::vector<double>{-1.0, -0.5, 0.0}),
      rclcpp::Parameter(
        "attached_boxes.vehicle.max", std::vector<double>{1.0, 0.5, 0.4}),
      rclcpp::Parameter("invert", true),
    }), FrontendKind::LaserScan);

  EXPECT_STREQ(robot_self_filter_model::modelSourceName(params.model_source), "attached_box");
  ASSERT_EQ(attachedBoxModelSource(params).boxes.size(), 1U);
  EXPECT_TRUE(params.filter_config.invert);
}

TEST_F(ConfigManagerTest, LoadsLaserScanWithUrdfAndIntersectionMask) {
  const auto params = loadConfig(
    makeNode(
    {
      rclcpp::Parameter("model.source", std::string("URDF")),
      rclcpp::Parameter("robot_description", std::string("<robot name=\"laser_test\"/>")),
      rclcpp::Parameter("links.names", std::vector<std::string>{"base_link"}),
      rclcpp::Parameter("mask.mode", std::string("INTERSECTION")),
      rclcpp::Parameter("sensor_frame", std::string("laser")),
    }), FrontendKind::LaserScan);

  const auto & model_source = urdfModelSource(params);
  EXPECT_STREQ(robot_self_filter_model::modelSourceName(params.model_source), "urdf");
  ASSERT_EQ(model_source.link_expansions.size(), 1U);
  EXPECT_EQ(model_source.link_expansions.count("base_link"), 1U);
  EXPECT_EQ(
    params.filter_config.mode,
    robot_self_filter_pipeline::FilterMode::Intersection);
  EXPECT_EQ(params.filter_config.intersection.sensor_frame, "laser");
}

TEST_F(ConfigManagerTest, RejectsLaserScanParametersFromWrongModelFamily) {
  expectLoadThrows(
    {
      rclcpp::Parameter("model.source", std::string("attached_box")),
      rclcpp::Parameter("attached_boxes.names", std::vector<std::string>{"vehicle"}),
      rclcpp::Parameter(
        "model.urdf.include_links", std::vector<std::string>{"base_link"}),
    }, "incompatible", FrontendKind::LaserScan);
}

TEST_F(ConfigManagerTest, RejectsUnknownLaserScanParameter) {
  expectLoadThrows(
    {
      rclcpp::Parameter("model.source", std::string("attached_box")),
      rclcpp::Parameter("attached_boxes.names", std::vector<std::string>{"vehicle"}),
      rclcpp::Parameter("legacy.box_padding", 0.1),
    }, "legacy.box_padding", FrontendKind::LaserScan);
}

TEST_F(ConfigManagerTest, LaserScanUsesCompactNanPolicy) {
  const auto params = loadConfig(
    makeNode(
    {
      rclcpp::Parameter("model.source", std::string("attached_box")),
      rclcpp::Parameter("attached_boxes.names", std::vector<std::string>{"vehicle"}),
    }), FrontendKind::LaserScan);

  EXPECT_FALSE(params.filter_config.keep_organized);
  EXPECT_EQ(
    params.filter_config.removed_point_policy,
    robot_self_filter_pipeline::RemovedPointPolicy::NaN);
}

TEST_F(ConfigManagerTest, RejectsPointCloudOnlyParametersForLaserScan) {
  expectLoadThrows(
    {
      rclcpp::Parameter("model.source", std::string("attached_box")),
      rclcpp::Parameter("attached_boxes.names", std::vector<std::string>{"vehicle"}),
      rclcpp::Parameter("keep_organized", true),
    }, "keep_organized", FrontendKind::LaserScan);
  expectLoadThrows(
    {
      rclcpp::Parameter("model.source", std::string("attached_box")),
      rclcpp::Parameter("attached_boxes.names", std::vector<std::string>{"vehicle"}),
      rclcpp::Parameter("zero_for_removed_points", true),
    }, "zero_for_removed_points", FrontendKind::LaserScan);
  expectLoadThrows(
    {
      rclcpp::Parameter("model.source", std::string("attached_box")),
      rclcpp::Parameter("attached_boxes.names", std::vector<std::string>{"vehicle"}),
      rclcpp::Parameter("point_type", std::string("xyz")),
    }, "point_type", FrontendKind::LaserScan);
  expectLoadThrows(
    {
      rclcpp::Parameter("model.source", std::string("attached_box")),
      rclcpp::Parameter("attached_boxes.names", std::vector<std::string>{"vehicle"}),
      rclcpp::Parameter("verbose", true),
    }, "verbose", FrontendKind::LaserScan);
  expectLoadThrows(
    {
      rclcpp::Parameter("model.source", std::string("attached_box")),
      rclcpp::Parameter("attached_boxes.names", std::vector<std::string>{"vehicle"}),
      rclcpp::Parameter("downsampling.enabled", false),
    }, "downsampling.enabled", FrontendKind::LaserScan);
}

TEST_F(ConfigManagerTest, RejectsLaserScanOnlyParametersForPointCloud) {
  auto overrides = makeBaseOverrides();
  overrides.emplace_back("output_scan_topic", std::string("scan_filtered"));
  expectLoadThrows(overrides, "output_scan_topic");

  overrides = makeBaseOverrides();
  overrides.emplace_back("laser_geometry.motion_compensation_enabled", true);
  expectLoadThrows(overrides, "laser_geometry.motion_compensation_enabled");

  overrides = makeBaseOverrides();
  overrides.emplace_back("output_cloud_topic", std::string("points_navigation"));
  expectLoadThrows(overrides, "output_cloud_topic");

  overrides = makeBaseOverrides();
  overrides.emplace_back("laser_geometry.fixed_frame", std::string("odom"));
  expectLoadThrows(overrides, "laser_geometry.fixed_frame");
}

TEST_F(ConfigManagerTest, LaserScanDefaultsRemainTransportSpecific) {
  const auto params = loadConfig(
    makeNode(
    {
      rclcpp::Parameter("attached_boxes.names", std::vector<std::string>{"vehicle"}),
    }), FrontendKind::LaserScan);
  EXPECT_STREQ(robot_self_filter_model::modelSourceName(params.model_source), "attached_box");
  EXPECT_EQ(params.laser_scan_config.input_topic, "sensors/lidar/hokuyo/scan_raw");
  EXPECT_EQ(params.laser_scan_config.output_scan_topic, "sensors/lidar/hokuyo/scan_self_filtered");
  EXPECT_EQ(
    params.laser_scan_config.output_cloud_topic,
    "sensors/lidar/hokuyo/points_self_filtered");
  EXPECT_FALSE(params.laser_scan_config.motion_compensation_enabled);
  EXPECT_EQ(params.laser_scan_config.fixed_frame, "odom");
  expectCommonRuntimeDefaults(params.runtime_config);
  EXPECT_TRUE(params.runtime_config.publish_markers);
  EXPECT_EQ(params.runtime_config.marker_topic, "self_filter/collision_shapes");
}

TEST_F(ConfigManagerTest, LoadsSharedRuntimeOverrides) {
  auto overrides = makeBaseOverrides();
  overrides.emplace_back("filter_frame", std::string("base_link"));
  overrides.emplace_back("tf_timeout_sec", 0.25);
  overrides.emplace_back("max_input_age_sec", 1.5);
  overrides.emplace_back("max_future_skew_sec", 0.2);
  overrides.emplace_back("output_timeout_sec", 2.0);
  overrides.emplace_back("publish_markers", true);
  overrides.emplace_back("marker_topic", std::string("debug/shapes"));

  const auto params = loadConfig(makeNode(overrides));
  const auto & runtime = params.runtime_config;
  EXPECT_EQ(runtime.filter_frame, "base_link");
  EXPECT_EQ(runtime.tf_timeout, std::chrono::milliseconds(250));
  EXPECT_DOUBLE_EQ(runtime.max_input_age_sec, 1.5);
  EXPECT_DOUBLE_EQ(runtime.max_future_skew_sec, 0.2);
  EXPECT_DOUBLE_EQ(runtime.output_timeout_sec, 2.0);
  EXPECT_TRUE(runtime.publish_markers);
  EXPECT_EQ(runtime.marker_topic, "debug/shapes");
}

TEST_F(ConfigManagerTest, RejectsMigratedCleanupParametersAndInvalidDownsampling) {
  auto overrides = makeBaseOverrides();
  overrides.emplace_back("cleanup.roi.enabled", true);
  expectLoadThrows(overrides, "Unsupported parameter override");
  for (const std::int64_t count : {std::int64_t{0}, std::int64_t{-1},
      std::numeric_limits<std::int64_t>::max()}) {
    overrides = makeBaseOverrides();
    overrides.emplace_back("downsampling.min_points", count);
    expectLoadThrows(overrides, "downsampling.min_points");
  }
}

TEST_F(ConfigManagerTest, DisabledDownsamplingLeavesUnusedNumericParametersUnchanged) {
  for (const auto & unused : std::vector<std::pair<double, std::int64_t>>{
      {0.0, std::numeric_limits<std::int64_t>::min()},
      {std::numeric_limits<double>::infinity(), 0},
      {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<std::int64_t>::max()}}) {
    auto overrides = makeBaseOverrides();
    overrides.emplace_back("downsampling.enabled", false);
    overrides.emplace_back("downsampling.leaf_size", unused.first);
    overrides.emplace_back("downsampling.min_points", unused.second);
    const auto node = makeNode(overrides);
    const auto parameters = loadConfig(node);
    EXPECT_FALSE(parameters.pointcloud_config.downsampling_enabled);
    EXPECT_FALSE(node->get_parameter("downsampling.enabled").as_bool());
    EXPECT_EQ(node->get_parameter("downsampling.min_points").as_int(), unused.second);
    const double leaf_size = node->get_parameter("downsampling.leaf_size").as_double();
    if (std::isnan(unused.first)) {
      EXPECT_TRUE(std::isnan(leaf_size));
    } else {
      EXPECT_EQ(leaf_size, unused.first);
    }
  }
}

TEST_F(ConfigManagerTest, RequiresBooleanDownsamplingFlag) {
  for (const auto & invalid : std::vector<rclcpp::Parameter>{
      rclcpp::Parameter("downsampling.enabled", std::string("false")),
      rclcpp::Parameter("downsampling.enabled", 0)}) {
    auto overrides = makeBaseOverrides();
    overrides.push_back(invalid);
    EXPECT_THROW(loadConfig(makeNode(overrides)),
      rclcpp::exceptions::InvalidParameterTypeException);
  }
}

TEST_F(ConfigManagerTest, RejectsInvalidMotionCompensationFramePair) {
  expectLoadThrows(
    {
      rclcpp::Parameter("model.source", std::string("attached_box")),
      rclcpp::Parameter("attached_boxes.names", std::vector<std::string>{"vehicle"}),
      rclcpp::Parameter("filter_frame", std::string("base_footprint")),
      rclcpp::Parameter("laser_geometry.motion_compensation_enabled", true),
      rclcpp::Parameter("laser_geometry.fixed_frame", std::string("base_footprint")),
    }, "distinct fixed_frame", FrontendKind::LaserScan);
}

TEST_F(ConfigManagerTest, CanonicalizesLegacyLeadingSlashFrameIds) {
  const auto pointcloud_node = makeNode(
    {
      rclcpp::Parameter("robot_description", std::string("<robot name=\"test\"/>")),
      rclcpp::Parameter("filter_frame", std::string("/base_footprint")),
      rclcpp::Parameter("mask.mode", std::string("intersection")),
      rclcpp::Parameter("sensor_frame", std::string("/ouster_link")),
    });
  const auto pointcloud = loadConfig(pointcloud_node);
  EXPECT_EQ(pointcloud.runtime_config.filter_frame, "base_footprint");
  EXPECT_EQ(pointcloud.filter_config.intersection.sensor_frame, "ouster_link");
  EXPECT_EQ(pointcloud_node->get_parameter("filter_frame").as_string(), "base_footprint");
  EXPECT_EQ(pointcloud_node->get_parameter("sensor_frame").as_string(), "ouster_link");

  const auto laser_node = makeNode(
    {
      rclcpp::Parameter("model.source", std::string("attached_box")),
      rclcpp::Parameter("filter_frame", std::string("/base_footprint")),
      rclcpp::Parameter("laser_geometry.fixed_frame", std::string("/odom")),
      rclcpp::Parameter("attached_boxes.names", std::vector<std::string>{"vehicle"}),
      rclcpp::Parameter(
        "attached_boxes.vehicle.frame_id", std::string("/base_footprint")),
    });
  const auto laser = loadConfig(laser_node, FrontendKind::LaserScan);
  EXPECT_EQ(laser.runtime_config.filter_frame, "base_footprint");
  EXPECT_EQ(laser.laser_scan_config.fixed_frame, "odom");
  EXPECT_EQ(laser_node->get_parameter("filter_frame").as_string(), "base_footprint");
  EXPECT_EQ(laser_node->get_parameter("laser_geometry.fixed_frame").as_string(), "odom");
  EXPECT_EQ(laser_node->get_parameter("attached_boxes.vehicle.frame_id").as_string(), "base_footprint");
  const auto & laser_model_source = attachedBoxModelSource(laser);
  ASSERT_EQ(laser_model_source.boxes.size(), 1U);
  EXPECT_EQ(laser_model_source.boxes.front().frame_id, "base_footprint");

}

TEST_F(ConfigManagerTest, RejectsMalformedFrameIds) {
  auto overrides = makeBaseOverrides();
  overrides.emplace_back("filter_frame", std::string("base footprint"));
  expectLoadThrows(overrides, "malformed frame ID");
}

TEST_F(ConfigManagerTest, RejectsWrongParameterTypesDuringStartup) {
  auto overrides = makeBaseOverrides();
  overrides.emplace_back("tf_timeout_sec", std::string("fast"));
  auto node = makeNode(overrides);
  ConfigManager manager(*node);
  EXPECT_THROW(
    manager.loadParameters(),
    rclcpp::exceptions::InvalidParameterTypeException);
}

} // namespace

TEST_F(ConfigManagerTest, IgnoresUnusedDisabledFeatureValues) {
  std::vector<rclcpp::Parameter> overrides{
    rclcpp::Parameter("model.source", std::string("attached_box")),
    rclcpp::Parameter("attached_boxes.names", std::vector<std::string>{"vehicle"}),
    rclcpp::Parameter("attached_boxes.vehicle.min", std::vector<double>{-1.0, -0.5, 0.0}),
    rclcpp::Parameter("attached_boxes.vehicle.max", std::vector<double>{1.0, 0.5, 0.4})};
  overrides.emplace_back("publish_markers", false);
  overrides.emplace_back("marker_topic", std::string(""));
  overrides.emplace_back("mask.mode", std::string("containment"));
  overrides.emplace_back("min_sensor_dist", -0.1);
  const auto parameters = loadConfig(makeNode(overrides));
  EXPECT_TRUE(parameters.runtime_config.marker_topic.empty());
  EXPECT_DOUBLE_EQ(parameters.filter_config.intersection.min_sensor_dist, -0.1);
  rclcpp::NodeOptions options;
  options.parameter_overrides(overrides);
  EXPECT_NO_THROW(robot_self_filter_ros::SelfFilterNodeHost(
    robot_self_filter_ros::makePointCloudFrontend(), options));
}

TEST_F(ConfigManagerTest, RequiresMarkerTopicOnlyWhenPublishingMarkers) {
  auto overrides = makeBaseOverrides();
  overrides.emplace_back("publish_markers", true);
  overrides.emplace_back("marker_topic", std::string(""));
  expectLoadThrows(overrides, "marker_topic");
}

TEST_F(ConfigManagerTest, RejectsTfTimeoutBeforeChronoConversion) {
  for (const double timeout : {-0.1, std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::max(),
      static_cast<double>(std::numeric_limits<std::int64_t>::max()) / 1e9}) {
    auto overrides = makeBaseOverrides();
    overrides.emplace_back("tf_timeout_sec", timeout);
    expectLoadThrows(overrides, "tf_timeout_sec");
  }
}

TEST_F(ConfigManagerTest, PreservesSubMillisecondTimeoutAndWritesBackEffectivePrecision) {
  for (const auto & test_case : std::vector<std::pair<double, std::int64_t>>{
      {0.0009, 900000}, {1.9e-9, 1}, {0.1e-9, 0}, {0.0, 0}}) {
    auto overrides = makeBaseOverrides();
    overrides.emplace_back("tf_timeout_sec", test_case.first);
    const auto node = makeNode(overrides);
    const auto parameters = loadConfig(node);
    EXPECT_EQ(parameters.runtime_config.tf_timeout.count(), test_case.second);
    EXPECT_DOUBLE_EQ(node->get_parameter("tf_timeout_sec").as_double(),
      std::chrono::duration<double>(parameters.runtime_config.tf_timeout).count());
  }
}

TEST_F(ConfigManagerTest, RejectsNumericSettingsBeforeConstructingConsumers) {
  for (const auto & invalid : std::vector<rclcpp::Parameter>{
      rclcpp::Parameter("max_input_age_sec", -0.1),
      rclcpp::Parameter("max_input_age_sec", std::numeric_limits<double>::quiet_NaN()),
      rclcpp::Parameter("max_future_skew_sec", -0.1),
      rclcpp::Parameter("max_future_skew_sec", std::numeric_limits<double>::infinity()),
      rclcpp::Parameter("output_timeout_sec", 0.0),
      rclcpp::Parameter("output_timeout_sec", std::numeric_limits<double>::quiet_NaN()),
      rclcpp::Parameter("downsampling.leaf_size", 0.0),
      rclcpp::Parameter("downsampling.leaf_size", std::numeric_limits<double>::infinity())}) {
    auto overrides = makeBaseOverrides();
    overrides.push_back(invalid);
    expectLoadThrows(overrides, invalid.get_name());
  }
}

TEST_F(ConfigManagerTest, RequiresExplicitUrdfLinksWhenAutoDiscoveryIsDisabled) {
  auto overrides = makeBaseOverrides();
  overrides.emplace_back("model.urdf.auto_discover_collision_links", false);
  expectLoadThrows(overrides, "model.urdf.include_links");
  overrides.emplace_back("model.urdf.include_links", std::vector<std::string>{"base_link"});
  EXPECT_NO_THROW(loadConfig(makeNode(overrides)));
}

TEST_F(ConfigManagerTest, ValidatesPredeclaredLinkLeavesBeforeCopyingIntoFixedArrays) {
  const auto short_vector_node = makeNode(makeBaseOverrides());
  short_vector_node->declare_parameter("links.base_link.box_padding", std::vector<double>{0.1});
  EXPECT_THROW(loadConfig(short_vector_node), std::runtime_error);
  const auto negative_scale_node = makeNode(makeBaseOverrides());
  negative_scale_node->declare_parameter("links.base_link.generic_scale", -1.0);
  EXPECT_THROW(loadConfig(negative_scale_node), std::runtime_error);
}

TEST_F(ConfigManagerTest, FreezesNormalizedStartupParametersButAllowsEqualAndUnownedUpdates) {
  auto overrides = makeBaseOverrides();
  overrides.emplace_back("filter_frame", std::string("/base_footprint"));
  const auto node = makeNode(overrides);
  ConfigManager manager(*node);
  const auto parameters = manager.loadParameters();
  EXPECT_TRUE(node->set_parameter(rclcpp::Parameter("filter_frame", "base_footprint")).successful);
  EXPECT_TRUE(node->set_parameter(rclcpp::Parameter("downsampling.enabled", true)).successful);
  for (const auto & update : std::vector<rclcpp::Parameter>{
      rclcpp::Parameter("filter_frame", "odom"),
      rclcpp::Parameter("downsampling.enabled", false),
      rclcpp::Parameter("downsampling.leaf_size", 0.10),
      rclcpp::Parameter("links.base_link.generic_padding", 0.5),
      rclcpp::Parameter("model.source", "attached_box"),
      rclcpp::Parameter("links.names", std::vector<std::string>{})}) {
    const auto result = node->set_parameter(update);
    EXPECT_FALSE(result.successful) << update.get_name();
    EXPECT_NE(result.reason.find("restart"), std::string::npos);
  }
  // Humble can reject deleting a typed parameter before invoking our callback.
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("tf_timeout_sec")).successful);
  EXPECT_EQ(node->get_parameter("filter_frame").as_string(), parameters.runtime_config.filter_frame);
  EXPECT_DOUBLE_EQ(node->get_parameter("downsampling.leaf_size").as_double(),
    parameters.pointcloud_config.downsampling_leaf_size);
  EXPECT_EQ(node->get_parameter("downsampling.enabled").as_bool(),
    parameters.pointcloud_config.downsampling_enabled);
  node->declare_parameter("diagnostic_updater.period", 0.1);
  EXPECT_TRUE(node->set_parameter(rclcpp::Parameter("diagnostic_updater.period", 0.5)).successful);
  EXPECT_TRUE(node->set_parameter(rclcpp::Parameter("use_sim_time", true)).successful);

  // An atomic batch with a changed startup setting must not partially apply.
  const auto result = node->set_parameters_atomically({
    rclcpp::Parameter("diagnostic_updater.period", 0.25),
    rclcpp::Parameter("downsampling.leaf_size", 0.1)});
  EXPECT_FALSE(result.successful);
  EXPECT_DOUBLE_EQ(node->get_parameter("diagnostic_updater.period").as_double(), 0.5);
}

TEST_F(ConfigManagerTest, HostKeepsStartupParameterGuardAliveAfterConstruction) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({
    rclcpp::Parameter("model.source", "attached_box"),
    rclcpp::Parameter("attached_boxes.names", std::vector<std::string>{"vehicle"})});
  robot_self_filter_ros::SelfFilterNodeHost host(
    robot_self_filter_ros::makePointCloudFrontend(), options);
  EXPECT_TRUE(host.set_parameter(rclcpp::Parameter("downsampling.leaf_size", 0.05)).successful);
  EXPECT_FALSE(host.set_parameter(rclcpp::Parameter("downsampling.leaf_size", 0.1)).successful);
  EXPECT_FALSE(host.set_parameter(rclcpp::Parameter("attached_boxes.vehicle.min",
      std::vector<double>{-1.0, -0.5, 0.0})).successful);
  EXPECT_DOUBLE_EQ(host.get_parameter("downsampling.leaf_size").as_double(), 0.05);
}
