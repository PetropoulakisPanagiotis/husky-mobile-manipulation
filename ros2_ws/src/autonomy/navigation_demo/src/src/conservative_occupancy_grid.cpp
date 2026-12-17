#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"

namespace navigation_demo
{

class ConservativeOccupancyGrid final : public rclcpp::Node
{
public:
  ConservativeOccupancyGrid()
  : Node("conservative_occupancy_grid")
  {
    rcl_interfaces::msg::ParameterDescriptor startup_only;
    startup_only.read_only = true;
    input_topic_ = declare_parameter<std::string>(
      "input_topic", "navigation/octomap/projected_map_raw", startup_only);
    output_topic_ = declare_parameter<std::string>(
      "output_topic", "navigation/octomap/projected_map", startup_only);
    publish_rate_hz_ = declare_parameter<double>("publish_rate_hz", 2.0, startup_only);
    unknown_is_obstacle_ = declare_parameter<bool>("unknown_is_obstacle", true, startup_only);
    max_grid_cells_ = declare_parameter<std::int64_t>("max_grid_cells", 4000000, startup_only);

    validate_parameters();

    // This is a live obstacle stream. Keeping both sides volatile avoids the
    // transient-local/latching work that made every OctoMap output expensive.
    auto grid_qos = rclcpp::QoS(rclcpp::KeepLast(1));
    grid_qos.reliable();
    grid_qos.durability_volatile();

    grid_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(output_topic_, grid_qos);
    grid_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      input_topic_, grid_qos,
      std::bind(
        &ConservativeOccupancyGrid::grid_callback, this, std::placeholders::_1));
    if (
      std::string(grid_sub_->get_topic_name()) ==
      std::string(grid_pub_->get_topic_name()))
    {
      throw std::invalid_argument(
              "input_topic and output_topic resolve/remap to the same topic '" +
              std::string(grid_pub_->get_topic_name()) +
              "'; refusing an OccupancyGrid republishing loop");
    }

    const auto period = std::chrono::duration<double>(1.0 / publish_rate_hz_);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&ConservativeOccupancyGrid::publish_latest_grid, this));

    const int unknown_replacement =
      unknown_is_obstacle_ ? static_cast<int>(kOccupiedCell) : static_cast<int>(kFreeCell);
    RCLCPP_INFO(
      get_logger(),
      "Planner grid policy: '%s' -> '%s' at up to %.2f Hz; unknown(-1) -> %d (%s); "
      "max_cells=%lld; QoS=reliable/volatile",
      input_topic_.c_str(), output_topic_.c_str(), publish_rate_hz_,
      unknown_replacement, unknown_is_obstacle_ ? "occupied" : "free",
      static_cast<long long>(max_grid_cells_));
  }

private:
  void validate_parameters() const
  {
    if (input_topic_.empty() || output_topic_.empty()) {
      throw std::invalid_argument("input_topic and output_topic must not be empty");
    }
    if (
      !std::isfinite(publish_rate_hz_) || publish_rate_hz_ <= 0.0 ||
      publish_rate_hz_ > 20.0)
    {
      throw std::invalid_argument("publish_rate_hz must be in (0, 20]");
    }
    if (max_grid_cells_ < 1 || max_grid_cells_ > 100000000) {
      throw std::invalid_argument("max_grid_cells must be in [1, 100000000]");
    }
  }

  void grid_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    if (msg->header.frame_id.empty()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Ignoring OccupancyGrid on '%s' with an empty frame_id.", input_topic_.c_str());
      return;
    }

    const auto width = static_cast<std::size_t>(msg->info.width);
    const auto height = static_cast<std::size_t>(msg->info.height);
    if (height != 0U && width > std::numeric_limits<std::size_t>::max() / height) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Ignoring OccupancyGrid whose width*height overflows size_t.");
      return;
    }
    const auto expected_cells = width * height;
    if (expected_cells == 0U) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Ignoring empty OccupancyGrid on '%s'.", input_topic_.c_str());
      return;
    }
    if (expected_cells > static_cast<std::size_t>(max_grid_cells_)) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Ignoring OccupancyGrid with %zu cells; configured maximum is %lld. "
        "The planner will hold when the last accepted grid becomes stale.",
        expected_cells, static_cast<long long>(max_grid_cells_));
      return;
    }
    if (msg->data.size() != expected_cells) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Ignoring malformed OccupancyGrid: data has %zu cells, metadata requires %zu.",
        msg->data.size(), expected_cells);
      return;
    }

    std::lock_guard<std::mutex> lock(grid_mutex_);
    latest_grid_ = msg;
    ++latest_sequence_;
  }

  void publish_latest_grid()
  {
    nav_msgs::msg::OccupancyGrid::SharedPtr source;
    std::uint64_t source_sequence = 0U;
    {
      std::lock_guard<std::mutex> lock(grid_mutex_);
      if (!latest_grid_ || latest_sequence_ == published_sequence_) {
        return;
      }
      source = latest_grid_;
      source_sequence = latest_sequence_;
    }

    try {
      // Preserve the source header stamp intentionally: downstream freshness
      // checks must measure the age of OctoMap data, not this adapter's timer.
      auto output = *source;
      const std::int8_t unknown_replacement =
        unknown_is_obstacle_ ? kOccupiedCell : kFreeCell;
      std::size_t replaced = 0U;
      for (auto & cell : output.data) {
        if (cell == kUnknownCell) {
          cell = unknown_replacement;
          ++replaced;
        }
      }

      grid_pub_->publish(output);
      {
        std::lock_guard<std::mutex> lock(grid_mutex_);
        published_sequence_ = source_sequence;
      }

      RCLCPP_DEBUG(
        get_logger(),
        "Published planner grid with %zu/%zu unknown cells mapped to %s.",
        replaced, output.data.size(), unknown_is_obstacle_ ? "occupied" : "free");
    } catch (const std::exception & ex) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Failed to create conservative OccupancyGrid: %s", ex.what());
    }
  }

  static constexpr std::int8_t kUnknownCell{-1};
  static constexpr std::int8_t kFreeCell{0};
  static constexpr std::int8_t kOccupiedCell{100};

  std::string input_topic_;
  std::string output_topic_;
  double publish_rate_hz_{2.0};
  bool unknown_is_obstacle_{true};
  std::int64_t max_grid_cells_{4000000};

  std::mutex grid_mutex_;
  nav_msgs::msg::OccupancyGrid::SharedPtr latest_grid_;
  std::uint64_t latest_sequence_{0U};
  std::uint64_t published_sequence_{0U};

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace navigation_demo

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<navigation_demo::ConservativeOccupancyGrid>());
  } catch (const std::exception & ex) {
    std::cerr << "conservative_occupancy_grid fatal error: " << ex.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
