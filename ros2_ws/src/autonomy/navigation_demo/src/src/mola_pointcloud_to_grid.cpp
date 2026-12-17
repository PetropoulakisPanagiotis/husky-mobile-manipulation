#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace navigation_demo
{

class MolaPointCloudToGrid final : public rclcpp::Node
{
public:
  MolaPointCloudToGrid()
  : Node("mola_pointcloud_to_grid")
  {
    input_topic_ = declare_parameter<std::string>(
      "input_topic", "lidar_odometry/localmap_points");
    output_topic_ = declare_parameter<std::string>(
      "output_topic", "mola/occupancy_grid");
    frame_id_ = declare_parameter<std::string>("frame_id", "map");

    publish_rate_hz_ = declare_parameter<double>("publish_rate_hz", 1.0);
    input_timeout_sec_ = declare_parameter<double>("input_timeout_sec", 2.5);
    resolution_ = declare_parameter<double>("resolution", 0.10);
    min_height_ = declare_parameter<double>("min_height", 0.10);
    max_height_ = declare_parameter<double>("max_height", 1.80);
    padding_ = declare_parameter<double>("padding", 1.0);
    min_points_per_cell_ = declare_parameter<int>("min_points_per_cell", 1);
    point_stride_ = declare_parameter<int>("point_stride", 1);

    auto_bounds_ = declare_parameter<bool>("auto_bounds", true);
    fixed_min_x_ = declare_parameter<double>("fixed_min_x", -25.0);
    fixed_max_x_ = declare_parameter<double>("fixed_max_x", 25.0);
    fixed_min_y_ = declare_parameter<double>("fixed_min_y", -25.0);
    fixed_max_y_ = declare_parameter<double>("fixed_max_y", 25.0);

    unknown_as_free_ = declare_parameter<bool>("unknown_as_free", true);
    occupied_value_ = declare_parameter<int>("occupied_value", 100);
    free_value_ = declare_parameter<int>("free_value", 0);
    unknown_value_ = declare_parameter<int>("unknown_value", -1);
    max_grid_cells_ = declare_parameter<int64_t>("max_grid_cells", 4000000);

    validate_parameters();

    // Treat the MOLA local-map cloud as a live data stream. Volatile +
    // best-effort remains compatible with both volatile and reliable publishers
    // and avoids requiring a particular durability policy from MOLA.
    auto input_qos = rclcpp::QoS(rclcpp::KeepLast(1));
    input_qos.best_effort();
    input_qos.durability_volatile();

    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_, input_qos,
      std::bind(&MolaPointCloudToGrid::cloud_callback, this, std::placeholders::_1));

    auto output_qos = rclcpp::QoS(rclcpp::KeepLast(1));
    output_qos.reliable();
    output_qos.transient_local();
    grid_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(output_topic_, output_qos);
    if (
      std::string(cloud_sub_->get_topic_name()) ==
      std::string(grid_pub_->get_topic_name()))
    {
      throw std::invalid_argument(
              "input_topic and output_topic resolve/remap to the same topic '" +
              std::string(grid_pub_->get_topic_name()) + "'");
    }

    const auto period = std::chrono::duration<double>(1.0 / publish_rate_hz_);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&MolaPointCloudToGrid::publish_grid, this));

    RCLCPP_INFO(
      get_logger(),
      "MOLA point-map -> OccupancyGrid projector: '%s' -> '%s' at %.2f Hz, "
      "resolution=%.3f m, height=[%.2f, %.2f] m, input_timeout=%.2f s, auto_bounds=%s",
      input_topic_.c_str(), output_topic_.c_str(), publish_rate_hz_, resolution_,
      min_height_, max_height_, input_timeout_sec_, auto_bounds_ ? "true" : "false");

    if (unknown_as_free_) {
      RCLCPP_WARN(
        get_logger(),
        "unknown_as_free=true: cells with no projected obstacle point are published as FREE. "
        "This is useful for the demo/planning projection, but MOLA's 3D point map does not "
        "provide ray-traced free-space evidence. Do not treat this grid alone as a safety map.");
    }
  }

private:
  void validate_parameters()
  {
    if (input_topic_.empty() || output_topic_.empty()) {
      throw std::invalid_argument("input_topic and output_topic must not be empty");
    }
    if (!std::isfinite(publish_rate_hz_) || publish_rate_hz_ <= 0.0 || publish_rate_hz_ > 20.0) {
      throw std::invalid_argument("publish_rate_hz must be in (0, 20]");
    }
    if (!std::isfinite(input_timeout_sec_) || input_timeout_sec_ <= 0.0) {
      throw std::invalid_argument("input_timeout_sec must be > 0");
    }
    if (!std::isfinite(resolution_) || resolution_ <= 0.0 || resolution_ > 5.0) {
      throw std::invalid_argument("resolution must be in (0, 5] meters");
    }
    if (!std::isfinite(min_height_) || !std::isfinite(max_height_) ||
      min_height_ >= max_height_)
    {
      throw std::invalid_argument("min_height must be less than max_height");
    }
    if (!std::isfinite(padding_) || padding_ < 0.0 || padding_ > 100.0) {
      throw std::invalid_argument("padding must be in [0, 100] meters");
    }
    if (min_points_per_cell_ < 1 || min_points_per_cell_ > 10000) {
      throw std::invalid_argument("min_points_per_cell must be in [1, 10000]");
    }
    if (point_stride_ < 1 || point_stride_ > 1000) {
      throw std::invalid_argument("point_stride must be in [1, 1000]");
    }
    if (!auto_bounds_ &&
      (!(fixed_min_x_ < fixed_max_x_) || !(fixed_min_y_ < fixed_max_y_)))
    {
      throw std::invalid_argument(
              "fixed bounds require fixed_min_x < fixed_max_x and fixed_min_y < fixed_max_y");
    }
    if (occupied_value_ < 0 || occupied_value_ > 100 ||
      free_value_ < 0 || free_value_ > 100 ||
      unknown_value_ < -1 || unknown_value_ > 100)
    {
      throw std::invalid_argument(
              "OccupancyGrid values must be occupied/free in [0,100] and unknown in [-1,100]");
    }
    if (max_grid_cells_ < 1 || max_grid_cells_ > 100000000) {
      throw std::invalid_argument("max_grid_cells must be in [1, 100000000]");
    }
    if (frame_id_.empty()) {
      throw std::invalid_argument("frame_id must not be empty");
    }
  }

  void cloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    if (msg->header.frame_id.empty()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Ignoring local-map cloud with an empty frame_id.");
      return;
    }

    if (msg->header.frame_id != frame_id_) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Ignoring local-map cloud in frame '%s'; configured OccupancyGrid frame is '%s'. "
        "This node intentionally does not invent/approximate a TF transform.",
        msg->header.frame_id.c_str(), frame_id_.c_str());
      return;
    }

    std::lock_guard<std::mutex> lock(cloud_mutex_);
    latest_cloud_ = msg;
    last_cloud_receive_time_ = this->now();
  }

  void publish_grid()
  {
    sensor_msgs::msg::PointCloud2::SharedPtr cloud;
    std::optional<rclcpp::Time> receive_time;
    {
      std::lock_guard<std::mutex> lock(cloud_mutex_);
      cloud = latest_cloud_;
      receive_time = last_cloud_receive_time_;
    }

    if (!cloud || !receive_time.has_value()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Waiting for PointCloud2 on '%s'.", input_topic_.c_str());
      return;
    }

    const double input_age = (this->now() - receive_time.value()).seconds();
    if (input_age < 0.0 || input_age > input_timeout_sec_) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "MOLA local-map cloud is stale: age=%.3f s, limit=%.3f s. "
        "Not republishing an apparently fresh OccupancyGrid from stale data.",
        input_age, input_timeout_sec_);
      return;
    }

    try {
      auto grid = build_grid(*cloud);
      if (!grid) {
        return;
      }
      grid_pub_->publish(*grid);
    } catch (const std::exception & e) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Failed to build OccupancyGrid: %s", e.what());
    }
  }

  std::shared_ptr<nav_msgs::msg::OccupancyGrid> build_grid(
    const sensor_msgs::msg::PointCloud2 & cloud)
  {
    struct Point2D
    {
      float x;
      float y;
    };

    std::vector<Point2D> points;
    points.reserve(
      static_cast<std::size_t>(cloud.width) * static_cast<std::size_t>(cloud.height) /
      static_cast<std::size_t>(point_stride_) + 1U);

    double min_x = std::numeric_limits<double>::infinity();
    double max_x = -std::numeric_limits<double>::infinity();
    double min_y = std::numeric_limits<double>::infinity();
    double max_y = -std::numeric_limits<double>::infinity();

    sensor_msgs::PointCloud2ConstIterator<float> iter_x(cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(cloud, "z");

    std::size_t point_index = 0U;
    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z, ++point_index) {
      if ((point_index % static_cast<std::size_t>(point_stride_)) != 0U) {
        continue;
      }

      const float x = *iter_x;
      const float y = *iter_y;
      const float z = *iter_z;
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;
      }
      if (z < min_height_ || z > max_height_) {
        continue;
      }

      points.push_back(Point2D{x, y});
      min_x = std::min(min_x, static_cast<double>(x));
      max_x = std::max(max_x, static_cast<double>(x));
      min_y = std::min(min_y, static_cast<double>(y));
      max_y = std::max(max_y, static_cast<double>(y));
    }

    if (points.empty()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "No finite points remain after height filtering [%.2f, %.2f] m.",
        min_height_, max_height_);
      return nullptr;
    }

    if (!auto_bounds_) {
      min_x = fixed_min_x_;
      max_x = fixed_max_x_;
      min_y = fixed_min_y_;
      max_y = fixed_max_y_;
    } else {
      min_x -= padding_;
      max_x += padding_;
      min_y -= padding_;
      max_y += padding_;
    }

    const double origin_x = std::floor(min_x / resolution_) * resolution_;
    const double origin_y = std::floor(min_y / resolution_) * resolution_;
    const double snapped_max_x = std::ceil(max_x / resolution_) * resolution_;
    const double snapped_max_y = std::ceil(max_y / resolution_) * resolution_;

    const auto width = static_cast<std::size_t>(
      std::max(1.0, std::ceil((snapped_max_x - origin_x) / resolution_)));
    const auto height = static_cast<std::size_t>(
      std::max(1.0, std::ceil((snapped_max_y - origin_y) / resolution_)));

    if (width > std::numeric_limits<uint32_t>::max() ||
      height > std::numeric_limits<uint32_t>::max())
    {
      throw std::runtime_error("Grid width/height exceeds OccupancyGrid uint32 limits");
    }

    if (height != 0U && width > static_cast<std::size_t>(max_grid_cells_) / height) {
      throw std::runtime_error(
              "Requested grid exceeds max_grid_cells; increase resolution, use fixed bounds, "
              "or raise max_grid_cells deliberately");
    }

    const std::size_t cell_count = width * height;
    if (cell_count > static_cast<std::size_t>(max_grid_cells_)) {
      throw std::runtime_error(
              "Requested grid exceeds max_grid_cells; increase resolution, use fixed bounds, "
              "or raise max_grid_cells deliberately");
    }

    std::vector<uint16_t> hits(cell_count, 0U);

    for (const auto & point : points) {
      const auto gx = static_cast<int64_t>(std::floor((point.x - origin_x) / resolution_));
      const auto gy = static_cast<int64_t>(std::floor((point.y - origin_y) / resolution_));

      if (gx < 0 || gy < 0 ||
        gx >= static_cast<int64_t>(width) || gy >= static_cast<int64_t>(height))
      {
        continue;
      }

      const std::size_t idx =
        static_cast<std::size_t>(gy) * width + static_cast<std::size_t>(gx);
      if (hits[idx] < static_cast<uint16_t>(min_points_per_cell_)) {
        ++hits[idx];
      }
    }

    auto grid = std::make_shared<nav_msgs::msg::OccupancyGrid>();
    // Preserve the source cloud timestamp. The output publisher is latched, but
    // freshness is governed by the receive-time timeout above.
    grid->header.stamp = cloud.header.stamp;
    grid->header.frame_id = frame_id_;
    grid->info.map_load_time = grid->header.stamp;
    grid->info.resolution = static_cast<float>(resolution_);
    grid->info.width = static_cast<uint32_t>(width);
    grid->info.height = static_cast<uint32_t>(height);
    grid->info.origin.position.x = origin_x;
    grid->info.origin.position.y = origin_y;
    grid->info.origin.position.z = 0.0;
    grid->info.origin.orientation.x = 0.0;
    grid->info.origin.orientation.y = 0.0;
    grid->info.origin.orientation.z = 0.0;
    grid->info.origin.orientation.w = 1.0;

    const int8_t background = static_cast<int8_t>(
      unknown_as_free_ ? free_value_ : unknown_value_);
    grid->data.assign(cell_count, background);

    for (std::size_t idx = 0U; idx < cell_count; ++idx) {
      if (hits[idx] >= static_cast<uint16_t>(min_points_per_cell_)) {
        grid->data[idx] = static_cast<int8_t>(occupied_value_);
      }
    }

    RCLCPP_DEBUG(
      get_logger(),
      "Published grid %zux%zu (%.1f x %.1f m), projected points=%zu",
      width, height, width * resolution_, height * resolution_, points.size());

    return grid;
  }

  std::string input_topic_;
  std::string output_topic_;
  std::string frame_id_;

  double publish_rate_hz_{1.0};
  double input_timeout_sec_{2.5};
  double resolution_{0.10};
  double min_height_{0.10};
  double max_height_{1.80};
  double padding_{1.0};
  int min_points_per_cell_{1};
  int point_stride_{1};

  bool auto_bounds_{true};
  double fixed_min_x_{-25.0};
  double fixed_max_x_{25.0};
  double fixed_min_y_{-25.0};
  double fixed_max_y_{25.0};

  bool unknown_as_free_{true};
  int occupied_value_{100};
  int free_value_{0};
  int unknown_value_{-1};
  int64_t max_grid_cells_{4000000};

  std::mutex cloud_mutex_;
  sensor_msgs::msg::PointCloud2::SharedPtr latest_cloud_;
  std::optional<rclcpp::Time> last_cloud_receive_time_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace navigation_demo

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<navigation_demo::MolaPointCloudToGrid>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("mola_pointcloud_to_grid"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
