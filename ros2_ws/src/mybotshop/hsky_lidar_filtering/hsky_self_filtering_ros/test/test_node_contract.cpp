// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include "frontends/filter_frontend.hpp"
#include "node/self_filter_node_host.hpp"

namespace
{

std::vector<rclcpp::Parameter> attachedBoxModelParameters()
{
  return {
    rclcpp::Parameter("model.source", std::string("attached_box")),
    rclcpp::Parameter("attached_boxes.names", std::vector<std::string>{"vehicle"}),
    rclcpp::Parameter("attached_boxes.vehicle.frame_id", std::string("base_footprint")),
    rclcpp::Parameter(
      "attached_boxes.vehicle.min", std::vector<double>{-1.0, -0.5, 0.0}),
    rclcpp::Parameter(
      "attached_boxes.vehicle.max", std::vector<double>{1.0, 0.5, 0.5}),
  };
}

rclcpp::NodeOptions optionsWith(std::vector<rclcpp::Parameter> parameters)
{
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(false);
  options.parameter_overrides(std::move(parameters));
  return options;
}

template<typename Query>
rclcpp::TopicEndpointInfo ownEndpoint(
  const rclcpp::Node & node,
  const std::string & topic,
  Query query)
{
  for (int attempt = 0; attempt < 100; ++attempt) {
    for (const auto & endpoint : query(node, topic)) {
      if (endpoint.node_name() == node.get_name() &&
        endpoint.node_namespace() == node.get_namespace())
      {
        return endpoint;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  throw std::runtime_error("Endpoint not discovered for topic " + topic);
}

rclcpp::TopicEndpointInfo ownPublisher(
  const rclcpp::Node & node, const std::string & topic)
{
  return ownEndpoint(
    node, topic,
    [](const rclcpp::Node & target, const std::string & name) {
      return target.get_publishers_info_by_topic(name);
    });
}

rclcpp::TopicEndpointInfo ownSubscription(
  const rclcpp::Node & node, const std::string & topic)
{
  return ownEndpoint(
    node, topic,
    [](const rclcpp::Node & target, const std::string & name) {
      return target.get_subscriptions_info_by_topic(name);
    });
}

// Some RMW versions (notably Fast DDS on Humble) cannot discover history depth.
// A zero graph depth is unavailable metadata, not the publisher's actual queue size.
// See https://github.com/ros2/rmw_fastrtps/issues/684.
void expectDiscoveredDepth(const rclcpp::TopicEndpointInfo & endpoint, std::size_t depth)
{
  const auto reported_depth = endpoint.qos_profile().depth();
  if (reported_depth != 0U) {
    EXPECT_EQ(reported_depth, depth);
  }
}

void expectReliableVolatile(const rclcpp::TopicEndpointInfo & endpoint, std::size_t depth)
{
  EXPECT_EQ(endpoint.qos_profile().reliability(), rclcpp::ReliabilityPolicy::Reliable);
  EXPECT_EQ(endpoint.qos_profile().durability(), rclcpp::DurabilityPolicy::Volatile);
  expectDiscoveredDepth(endpoint, depth);
}

void expectSensorData(const rclcpp::TopicEndpointInfo & endpoint)
{
  EXPECT_EQ(endpoint.qos_profile().reliability(), rclcpp::ReliabilityPolicy::BestEffort);
  EXPECT_EQ(endpoint.qos_profile().durability(), rclcpp::DurabilityPolicy::Volatile);
}

class NodeContractTest : public ::testing::Test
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
};

class DescriptorOnlyFrontend final : public robot_self_filter_ros::FilterFrontend
{
public:
  explicit DescriptorOnlyFrontend(robot_self_filter_ros::FrontendDescriptor descriptor)
  : descriptor_(std::move(descriptor)) {}

  const robot_self_filter_ros::FrontendDescriptor & descriptor() const override
  {
    return descriptor_;
  }

  void start(
    robot_self_filter_ros::SelfFilterNodeHost &,
    const robot_self_filter_ros::LoadedParameters &,
    robot_self_filter_model::CollisionBodies) override
  {
  }

private:
  robot_self_filter_ros::FrontendDescriptor descriptor_;
};

std::unique_ptr<DescriptorOnlyFrontend> frontendWith(
  robot_self_filter_ros::FrontendDescriptor descriptor)
{
  return std::make_unique<DescriptorOnlyFrontend>(std::move(descriptor));
}

TEST(FrontendDescriptorTest, PreservesFrontendIdentityAndDiagnostics)
{
  const auto pointcloud = robot_self_filter_ros::makePointCloudFrontend();
  EXPECT_EQ(
    pointcloud->descriptor().kind,
    robot_self_filter_ros::FrontendKind::PointCloud);
  EXPECT_EQ(pointcloud->descriptor().default_node_name, "pointcloud_self_filter");
  EXPECT_EQ(pointcloud->descriptor().hardware_id, "hsky_pointcloud_self_filter");
  EXPECT_EQ(pointcloud->descriptor().diagnostic_task, "PointCloud self filter");

  const auto laserscan = robot_self_filter_ros::makeLaserScanFrontend();
  EXPECT_EQ(
    laserscan->descriptor().kind,
    robot_self_filter_ros::FrontendKind::LaserScan);
  EXPECT_EQ(laserscan->descriptor().default_node_name, "laserscan_self_filter");
  EXPECT_EQ(laserscan->descriptor().hardware_id, "hsky_laserscan_self_filter");
  EXPECT_EQ(laserscan->descriptor().diagnostic_task, "LaserScan self filter");
}

TEST_F(NodeContractTest, HostRejectsMissingFrontendAndInvalidDescriptor)
{
  EXPECT_THROW(
    robot_self_filter_ros::SelfFilterNodeHost(
      std::unique_ptr<robot_self_filter_ros::FilterFrontend>{}),
    std::invalid_argument);

  EXPECT_THROW(
    robot_self_filter_ros::SelfFilterNodeHost(
      frontendWith(
        {robot_self_filter_ros::FrontendKind::PointCloud, "", "hardware", "diagnostics"})),
    std::invalid_argument);
  EXPECT_THROW(
    robot_self_filter_ros::SelfFilterNodeHost(
      frontendWith(
        {static_cast<robot_self_filter_ros::FrontendKind>(255), "node", "hardware",
          "diagnostics"})),
    std::invalid_argument);
  EXPECT_THROW(
    robot_self_filter_ros::SelfFilterNodeHost(
      frontendWith(
        {robot_self_filter_ros::FrontendKind::PointCloud, "node", "", "diagnostics"})),
    std::invalid_argument);
  EXPECT_THROW(
    robot_self_filter_ros::SelfFilterNodeHost(
      frontendWith(
        {robot_self_filter_ros::FrontendKind::PointCloud, "node", "hardware", ""})),
    std::invalid_argument);
}

TEST_F(NodeContractTest, PointCloudTopicsTypesAndQosRemainStable)
{
  auto parameters = attachedBoxModelParameters();
  parameters.emplace_back("input_topic", "contract/points_raw");
  parameters.emplace_back("output_topic", "contract/points_navigation");
  parameters.emplace_back("self_only_output_topic", "contract/points_filtered");
  parameters.emplace_back("publish_markers", true);
  parameters.emplace_back("marker_topic", "contract/pointcloud_markers");
  auto node = std::make_shared<robot_self_filter_ros::SelfFilterNodeHost>(
    robot_self_filter_ros::makePointCloudFrontend(),
    optionsWith(std::move(parameters)));

  EXPECT_STREQ(node->get_name(), "pointcloud_self_filter");
  const auto input = ownSubscription(*node, "/contract/points_raw");
  EXPECT_EQ(input.topic_type(), "sensor_msgs/msg/PointCloud2");
  expectSensorData(input);

  for (const std::string topic : {
      "/contract/points_navigation", "/contract/points_filtered"})
  {
    const auto output = ownPublisher(*node, topic);
    EXPECT_EQ(output.topic_type(), "sensor_msgs/msg/PointCloud2");
    expectReliableVolatile(output, 10U);
  }
  const auto markers = ownPublisher(*node, "/contract/pointcloud_markers");
  EXPECT_EQ(markers.topic_type(), "visualization_msgs/msg/MarkerArray");
  EXPECT_EQ(markers.qos_profile().reliability(), rclcpp::ReliabilityPolicy::Reliable);
  EXPECT_EQ(markers.qos_profile().durability(), rclcpp::DurabilityPolicy::TransientLocal);
  expectDiscoveredDepth(markers, 1U);
}

TEST_F(NodeContractTest, LaserScanTopicsTypesAndQosRemainStable)
{
  auto parameters = attachedBoxModelParameters();
  parameters.emplace_back("input_topic", "contract/scan_raw");
  parameters.emplace_back("output_scan_topic", "contract/scan_filtered");
  parameters.emplace_back("output_cloud_topic", "contract/scan_navigation");
  parameters.emplace_back("publish_markers", true);
  parameters.emplace_back("marker_topic", "contract/laserscan_markers");
  auto node = std::make_shared<robot_self_filter_ros::SelfFilterNodeHost>(
    robot_self_filter_ros::makeLaserScanFrontend(),
    optionsWith(std::move(parameters)));

  EXPECT_STREQ(node->get_name(), "laserscan_self_filter");
  const auto input = ownSubscription(*node, "/contract/scan_raw");
  EXPECT_EQ(input.topic_type(), "sensor_msgs/msg/LaserScan");
  expectSensorData(input);

  const auto scan = ownPublisher(*node, "/contract/scan_filtered");
  EXPECT_EQ(scan.topic_type(), "sensor_msgs/msg/LaserScan");
  expectReliableVolatile(scan, 10U);
  const auto cloud = ownPublisher(*node, "/contract/scan_navigation");
  EXPECT_EQ(cloud.topic_type(), "sensor_msgs/msg/PointCloud2");
  expectReliableVolatile(cloud, 10U);

  const auto markers = ownPublisher(*node, "/contract/laserscan_markers");
  EXPECT_EQ(markers.topic_type(), "visualization_msgs/msg/MarkerArray");
  EXPECT_EQ(markers.qos_profile().reliability(), rclcpp::ReliabilityPolicy::Reliable);
  EXPECT_EQ(markers.qos_profile().durability(), rclcpp::DurabilityPolicy::TransientLocal);
  expectDiscoveredDepth(markers, 1U);
}

TEST_F(NodeContractTest, LaserScanFiltersInsideThePublishedLowBoxAndKeepsReturnsAboveIt)
{
  const std::vector<double> lo{-0.7, -0.4, 0.18};
  const std::vector<double> hi{0.6, 0.4, 0.30};
  auto node = std::make_shared<robot_self_filter_ros::SelfFilterNodeHost>(
    robot_self_filter_ros::makeLaserScanFrontend(), optionsWith({
      rclcpp::Parameter("model.source", std::string("attached_box")),
      rclcpp::Parameter("attached_boxes.names", std::vector<std::string>{"vehicle"}),
      rclcpp::Parameter("attached_boxes.vehicle.frame_id", std::string("base_footprint")),
      rclcpp::Parameter("attached_boxes.vehicle.min", lo),
      rclcpp::Parameter("attached_boxes.vehicle.max", hi),
      rclcpp::Parameter("input_topic", "low_box/scan"),
      rclcpp::Parameter("output_scan_topic", "low_box/filtered"),
      rclcpp::Parameter("publish_markers", true),
      rclcpp::Parameter("marker_topic", "low_box/marker")}));

  auto driver = std::make_shared<rclcpp::Node>("low_box_driver");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(driver);
  using MarkerArray = visualization_msgs::msg::MarkerArray;
  MarkerArray::ConstSharedPtr markers;
  auto marker_sub = driver->create_subscription<MarkerArray>(
    "low_box/marker", rclcpp::QoS(1).reliable().transient_local(),
    [&markers](MarkerArray::ConstSharedPtr m) {markers = std::move(m);});
  auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (!markers && std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_TRUE(markers);
  ASSERT_EQ(markers->markers.size(), 1U);
  const auto & box = markers->markers.front();
  EXPECT_EQ(box.type, visualization_msgs::msg::Marker::CUBE);
  EXPECT_EQ(box.action, visualization_msgs::msg::Marker::ADD);
  EXPECT_EQ(box.header.frame_id, "base_footprint");
  EXPECT_TRUE(box.frame_locked);
  EXPECT_DOUBLE_EQ(box.pose.position.x, (lo[0] + hi[0]) / 2);
  EXPECT_DOUBLE_EQ(box.pose.position.y, (lo[1] + hi[1]) / 2);
  EXPECT_DOUBLE_EQ(box.pose.position.z, (lo[2] + hi[2]) / 2);
  EXPECT_DOUBLE_EQ(box.scale.x, hi[0] - lo[0]);
  EXPECT_DOUBLE_EQ(box.scale.y, hi[1] - lo[1]);
  EXPECT_DOUBLE_EQ(box.scale.z, hi[2] - lo[2]);

  using LaserScan = sensor_msgs::msg::LaserScan;
  auto scan_pub = driver->create_publisher<LaserScan>("low_box/scan", rclcpp::SensorDataQoS());
  LaserScan::ConstSharedPtr filtered;
  auto scan_sub = driver->create_subscription<LaserScan>(
    "low_box/filtered", rclcpp::QoS(10),
    [&filtered](LaserScan::ConstSharedPtr m) {filtered = std::move(m);});
  LaserScan scan;
  scan.angle_min = 0.0F;
  scan.angle_max = 0.02F;
  scan.angle_increment = 0.01F;
  scan.range_min = 0.05F;
  scan.range_max = 10.0F;
  scan.ranges = {0.25F, 2.0F, 2.0F};
  for (const double height : {0.24, 0.40}) {
    scan.header.frame_id = height < hi[2] ? "laser_in_box" : "laser_above_box";
    geometry_msgs::msg::TransformStamped mount;
    mount.header.frame_id = box.header.frame_id;
    mount.child_frame_id = scan.header.frame_id;
    mount.transform.translation.z = height;
    mount.transform.rotation.w = 1.0;
    ASSERT_TRUE(node->tfBuffer().setTransform(mount, "low_box_test", true));
    deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while ((!filtered || filtered->header.frame_id != scan.header.frame_id) &&
      std::chrono::steady_clock::now() < deadline)
    {
      scan.header.stamp = driver->now();
      scan_pub->publish(scan);
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_TRUE(filtered);
    ASSERT_EQ(filtered->header.frame_id, scan.header.frame_id);
    ASSERT_EQ(filtered->ranges.size(), scan.ranges.size());
    if (height < hi[2]) {
      EXPECT_EQ(filtered->ranges[0], std::numeric_limits<float>::infinity());
    } else {
      EXPECT_FLOAT_EQ(filtered->ranges[0], scan.ranges[0]);
    }
    EXPECT_FLOAT_EQ(filtered->ranges[1], scan.ranges[1]);
  }
}

TEST_F(NodeContractTest, MissingModelTfSuppressesBothSensorOutputsUntilTransformArrives)
{
  auto parameters = attachedBoxModelParameters();
  parameters[2] = rclcpp::Parameter("attached_boxes.vehicle.frame_id", std::string("startup_missing_body"));
  parameters.emplace_back("max_input_age_sec", 0.0);
  parameters.emplace_back("tf_timeout_sec", 0.01);
  parameters.emplace_back("output_timeout_sec", 5.0);
  auto cloud_parameters = parameters;
  cloud_parameters.emplace_back("input_topic", "startup/cloud_raw");
  cloud_parameters.emplace_back("output_topic", "startup/cloud_downsampled");
  cloud_parameters.emplace_back("self_only_output_topic", "startup/cloud_full");
  auto cloud_filter = std::make_shared<robot_self_filter_ros::SelfFilterNodeHost>(
    robot_self_filter_ros::makePointCloudFrontend(), optionsWith(cloud_parameters));
  parameters.emplace_back("input_topic", "startup/scan_raw");
  parameters.emplace_back("output_scan_topic", "startup/scan_filtered");
  parameters.emplace_back("output_cloud_topic", "startup/scan_cloud");
  auto scan_filter = std::make_shared<robot_self_filter_ros::SelfFilterNodeHost>(
    robot_self_filter_ros::makeLaserScanFrontend(), optionsWith(parameters));
  auto driver = std::make_shared<rclcpp::Node>("startup_contract_driver");
  auto cloud_publisher = driver->create_publisher<sensor_msgs::msg::PointCloud2>(
    "startup/cloud_raw", rclcpp::SensorDataQoS());
  auto scan_publisher = driver->create_publisher<sensor_msgs::msg::LaserScan>(
    "startup/scan_raw", rclcpp::SensorDataQoS());
  sensor_msgs::msg::PointCloud2::SharedPtr full, downsampled, scan_cloud;
  sensor_msgs::msg::LaserScan::SharedPtr filtered_scan;
  auto full_subscription = driver->create_subscription<sensor_msgs::msg::PointCloud2>(
    "startup/cloud_full", rclcpp::QoS(10),
    [&full](sensor_msgs::msg::PointCloud2::SharedPtr message) {full = std::move(message);});
  auto downsampled_subscription = driver->create_subscription<sensor_msgs::msg::PointCloud2>(
    "startup/cloud_downsampled", rclcpp::QoS(10),
    [&downsampled](sensor_msgs::msg::PointCloud2::SharedPtr message) {downsampled = std::move(message);});
  auto scan_cloud_subscription = driver->create_subscription<sensor_msgs::msg::PointCloud2>(
    "startup/scan_cloud", rclcpp::QoS(10),
    [&scan_cloud](sensor_msgs::msg::PointCloud2::SharedPtr message) {scan_cloud = std::move(message);});
  auto scan_subscription = driver->create_subscription<sensor_msgs::msg::LaserScan>(
    "startup/scan_filtered", rclcpp::QoS(10),
    [&filtered_scan](sensor_msgs::msg::LaserScan::SharedPtr message) {filtered_scan = std::move(message);});
  bool cloud_drop_reported = false;
  bool scan_drop_reported = false;
  auto diagnostics = driver->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", rclcpp::QoS(10),
    [&](diagnostic_msgs::msg::DiagnosticArray::SharedPtr message) {
      for (const auto & status : message->status) {
        if (status.message != "required TF/model state unavailable; filtered outputs suppressed") {continue;}
        if (status.hardware_id == "hsky_pointcloud_self_filter") {cloud_drop_reported = true;}
        if (status.hardware_id == "hsky_laserscan_self_filter") {scan_drop_reported = true;}
      }
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(driver);
  executor.add_node(cloud_filter);
  executor.add_node(scan_filter);
  pcl::PointCloud<pcl::PointXYZ> points;
  points.points = {pcl::PointXYZ(0.25F, 0.0F, 0.2F),
    pcl::PointXYZ(2.01F, 0.0F, 0.2F), pcl::PointXYZ(2.02F, 0.0F, 0.2F)};
  points.width = 3U;
  points.height = 1U;
  sensor_msgs::msg::PointCloud2 cloud;
  pcl::toROSMsg(points, cloud);
  cloud.header.frame_id = "base_footprint";
  sensor_msgs::msg::LaserScan scan;
  scan.header.frame_id = "base_footprint";
  scan.angle_min = 0.0F;
  scan.angle_increment = 0.01F;
  scan.angle_max = 0.02F;
  scan.range_min = 0.05F;
  scan.range_max = 10.0F;
  scan.ranges = {0.25F, 2.01F, 2.02F};
  scan.intensities = {1.0F, 2.0F, 3.0F};
  auto publish_inputs = [&]() {
      cloud.header.stamp = driver->now();
      scan.header.stamp = cloud.header.stamp;
      cloud_publisher->publish(cloud);
      scan_publisher->publish(scan);
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    };
  auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while ((!cloud_drop_reported || !scan_drop_reported) && std::chrono::steady_clock::now() < deadline) {
    publish_inputs();
  }
  ASSERT_TRUE(cloud_drop_reported);
  ASSERT_TRUE(scan_drop_reported);
  EXPECT_FALSE(full);
  EXPECT_FALSE(downsampled);
  EXPECT_FALSE(filtered_scan);
  EXPECT_FALSE(scan_cloud);

  tf2_ros::StaticTransformBroadcaster broadcaster(driver);
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "base_footprint";
  transform.header.stamp = driver->now();
  transform.child_frame_id = "startup_missing_body";
  transform.transform.rotation.w = 1.0;
  broadcaster.sendTransform(transform);
  deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while ((!full || !downsampled || !filtered_scan || !scan_cloud) &&
    std::chrono::steady_clock::now() < deadline)
  {
    publish_inputs();
  }
  ASSERT_TRUE(full);
  ASSERT_TRUE(downsampled);
  ASSERT_TRUE(filtered_scan);
  ASSERT_TRUE(scan_cloud);
  EXPECT_EQ(full->width, 2U);
  EXPECT_EQ(downsampled->width, 1U);
  EXPECT_EQ(scan_cloud->width, 2U);
  ASSERT_EQ(filtered_scan->ranges.size(), 3U);
  EXPECT_TRUE(std::isinf(filtered_scan->ranges[0]));
  EXPECT_FLOAT_EQ(filtered_scan->ranges[1], 2.01F);
  EXPECT_EQ(filtered_scan->intensities[0], 0.0F);
  pcl::PointCloud<pcl::PointXYZ> selected;
  pcl::fromROSMsg(*downsampled, selected);
  ASSERT_EQ(selected.size(), 1U);
  EXPECT_FLOAT_EQ(selected[0].x, 2.01F);
}

}  // namespace
