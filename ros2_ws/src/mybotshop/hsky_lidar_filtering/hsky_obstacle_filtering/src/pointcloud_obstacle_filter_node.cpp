// SPDX-License-Identifier: BSD-3-Clause
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <pcl_conversions/pcl_conversions.h>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "hsky_lidar_fusion/pointcloud2_xyz.hpp"
#include "hsky_obstacle_filtering/obstacle_filter_pipeline.h"

namespace hsky_obstacle_filtering
{
class PointCloudObstacleFilterNode final : public rclcpp::Node
{
public:
  explicit PointCloudObstacleFilterNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void cloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr input);

  std::string filter_frame_;
  std::unique_ptr<ObstacleFilterPipeline> pipeline_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_guard_;
};

PointCloudObstacleFilterNode::PointCloudObstacleFilterNode(const rclcpp::NodeOptions & options)
: Node("pointcloud_obstacle_filter", options)
{
  const auto input_topic = declare_parameter<std::string>("input_topic", "sensors/lidar/fused/points_merged");
  const auto output_topic = declare_parameter<std::string>("output_topic", "sensors/lidar/fused/points_obstacles");
  const auto topics = get_node_topics_interface();
  if (topics->resolve_topic_name(input_topic) == topics->resolve_topic_name(output_topic)) {
    throw std::invalid_argument("Obstacle filter input and output must resolve to distinct topics");
  }
  filter_frame_ = declare_parameter<std::string>("filter_frame", "base_footprint");
  const auto envelope_min = declare_parameter<std::vector<double>>("envelope.min", std::vector<double>{});
  const auto envelope_max = declare_parameter<std::vector<double>>("envelope.max", std::vector<double>{});
  if (envelope_min.size() != 3U || envelope_max.size() != 3U) {
    throw std::invalid_argument("Shared envelope.min/max must each contain three values");
  }
  ObstacleFilterConfig config;
  std::copy(envelope_min.begin(), envelope_min.end(), config.robot_envelope_min.begin());
  std::copy(envelope_max.begin(), envelope_max.end(), config.robot_envelope_max.begin());
  config.roi_height.roi_enabled = declare_parameter<bool>("cleanup.roi.enabled", config.roi_height.roi_enabled);
  const auto roi_min = declare_parameter<std::vector<double>>(
    "cleanup.roi.min", std::vector<double>(config.roi_height.roi_min.begin(), config.roi_height.roi_min.end()));
  const auto roi_max = declare_parameter<std::vector<double>>(
    "cleanup.roi.max", std::vector<double>(config.roi_height.roi_max.begin(), config.roi_height.roi_max.end()));
  if (config.roi_height.roi_enabled) {
    if (roi_min.size() != 3U || roi_max.size() != 3U) {
      throw std::invalid_argument("cleanup.roi.min/max must each contain three values");
    }
    std::copy(roi_min.begin(), roi_min.end(), config.roi_height.roi_min.begin());
    std::copy(roi_max.begin(), roi_max.end(), config.roi_height.roi_max.begin());
  }
  config.roi_height.height_enabled = declare_parameter<bool>("cleanup.height.enabled", config.roi_height.height_enabled);
  config.roi_height.min_height = declare_parameter<double>("cleanup.height.min", config.roi_height.min_height);
  config.roi_height.max_height = declare_parameter<double>("cleanup.height.max", config.roi_height.max_height);
  config.voxel.enabled = declare_parameter<bool>("cleanup.voxel.enabled", config.voxel.enabled);
  config.voxel.leaf_size = declare_parameter<double>("cleanup.voxel.leaf_size", config.voxel.leaf_size);
  const auto min_points = declare_parameter<std::int64_t>(
    "cleanup.voxel.min_points", static_cast<std::int64_t>(config.voxel.min_points));
  if (config.voxel.enabled) {
    if (min_points < 0) {throw std::invalid_argument("cleanup.voxel.min_points cannot be negative");}
    config.voxel.min_points = static_cast<std::size_t>(min_points);
  }
  pipeline_ = std::make_unique<ObstacleFilterPipeline>(config);

  // The validated pipeline and ROS entities use startup copies of these values.
  std::unordered_map<std::string, rclcpp::ParameterValue> startup_values;
  for (const auto * name : {
      "input_topic", "output_topic", "filter_frame", "envelope.min", "envelope.max",
      "cleanup.roi.enabled", "cleanup.roi.min", "cleanup.roi.max",
      "cleanup.height.enabled", "cleanup.height.min", "cleanup.height.max",
      "cleanup.voxel.enabled", "cleanup.voxel.leaf_size", "cleanup.voxel.min_points"})
  {
    startup_values.emplace(name, get_parameter(name).get_parameter_value());
  }
  parameter_guard_ = add_on_set_parameters_callback(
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
            "' is fixed at startup; restart the obstacle filter to change it";
          break;
        }
      }
      return result;
    });

  publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic, rclcpp::SensorDataQoS());
  subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    input_topic, rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr input) {cloudCallback(std::move(input));});
}

void PointCloudObstacleFilterNode::cloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr input)
{
  if (input->header.frame_id != filter_frame_) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
      "Dropping fused cloud with an unexpected frame");
    return;
  }
  try {
    pcl::PointCloud<pcl::PointXYZ> cloud;
    hsky_lidar_fusion::readPointCloud2Xyz(*input, cloud);
    const auto obstacles = pipeline_->process(cloud);
    sensor_msgs::msg::PointCloud2 output;
    pcl::toROSMsg(obstacles, output);
    output.header = input->header;
    publisher_->publish(output);
  } catch (const std::exception & exception) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
      "Dropping fused cloud after cleanup failure: %s", exception.what());
  }
}

}  // namespace hsky_obstacle_filtering

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<hsky_obstacle_filtering::PointCloudObstacleFilterNode>());
  } catch (const std::exception & exception) {
    RCLCPP_FATAL(rclcpp::get_logger("pointcloud_obstacle_filter"), "%s", exception.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
