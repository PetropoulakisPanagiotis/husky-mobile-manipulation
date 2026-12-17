#include "gpu_lidar_config.hpp"
#include "lidar_range_noise.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include <mujoco_ros2_control_plugins/mujoco_ros2_control_plugins_base.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace hsky_mujoco
{
namespace
{
using gpu_lidar::config;
using Cloud = sensor_msgs::msg::PointCloud2;
using Scan = sensor_msgs::msg::LaserScan;

struct Sensor
{
  int ranges_address;
  int stamp_address;
  double last_stamp = -1.;
  double min_range;
  double max_range;
  std::unique_ptr<realtime_tools::RealtimePublisher<Scan>> scan;
  std::unique_ptr<realtime_tools::RealtimePublisher<Cloud>> cloud;
  std::vector<std::array<float, 3>> directions;
  std::unique_ptr<lidar::RangeNoise> noise;
};

double beam_angle(const std::array<double, 2> &limits, int index, int count)
{
  return count == 1 ? limits[0] : limits[0] + (limits[1] - limits[0]) * index / (count - 1);
}

Sensor create_sensor(const rclcpp::Node::SharedPtr &node, const mjModel *model, int index)
{
  const int instance = model->sensor_plugin[index];
  const auto resolution = config<int, 2>(model, instance, "resolution");
  const auto azimuth = config<double, 2>(model, instance, "azimuth_range");
  const auto elevation = config<double, 2>(model, instance, "elevation_range");
  const auto [width, height] = resolution;
  if (width <= 0 || height <= 0 || static_cast<int64_t>(width) * height != model->sensor_dim[index] ||
      model->plugin_statenum[instance] < 1 || model->sensor_objtype[index] != mjOBJ_SITE) {
    throw std::invalid_argument("Invalid lidar dimensions, timestamp or measurement site");
  }
  const char *name = mj_id2name(model, mjOBJ_SENSOR, index);
  const char *site = mj_id2name(model, mjOBJ_SITE, model->sensor_objid[index]);
  if (!name || !site) {
    throw std::invalid_argument("Lidar sensor and site must be named");
  }

  const auto prefix = "mujoco_plugins." + node->get_sub_namespace() + "." + name + ".";
  const auto parameter = [&](const std::string &key, const std::string &fallback) {
    return node->has_parameter(prefix + key) ? node->get_parameter(prefix + key).as_string() :
           node->declare_parameter<std::string>(prefix + key, fallback);
  };
  const auto frame = parameter("frame_name", site);
  const auto topic = parameter("topic", height == 1 ? "/scan" : "/points");
  Sensor sensor{};
  sensor.ranges_address = model->sensor_adr[index];
  sensor.stamp_address = model->plugin_stateadr[instance];
  sensor.min_range = config<double, 1>(model, instance, "min_range")[0];
  sensor.max_range = config<double, 1>(model, instance, "max_range")[0];
  if (sensor.min_range < 0. || sensor.max_range <= sensor.min_range) {
    throw std::invalid_argument("invalid lidar range limits");
  }
  const auto sigma_key = prefix + "noise_stddev";
  const auto seed_key = prefix + "noise_seed";
  const double sigma = node->has_parameter(sigma_key) ? node->get_parameter(sigma_key).as_double() :
    node->declare_parameter<double>(sigma_key, 0.);
  const int64_t seed = node->has_parameter(seed_key) ? node->get_parameter(seed_key).as_int() :
    node->declare_parameter<int64_t>(seed_key, 0);
  if (seed < 0 || seed > std::numeric_limits<std::uint32_t>::max()) {
    throw std::invalid_argument("lidar noise seed must be an unsigned 32-bit integer");
  }
  sensor.noise = std::make_unique<lidar::RangeNoise>(sigma, static_cast<std::uint32_t>(seed), index);

  if (height == 1) {
    sensor.scan = std::make_unique<realtime_tools::RealtimePublisher<Scan>>(
      node->create_publisher<Scan>(topic, 1));
    auto &msg = sensor.scan->msg_;
    msg.header.frame_id = frame;
    msg.angle_min = azimuth[0];
    msg.angle_max = azimuth[1];
    msg.angle_increment = width > 1 ? (azimuth[1] - azimuth[0]) / (width - 1) : 0.;
    msg.range_min = sensor.min_range;
    msg.range_max = sensor.max_range;
    msg.scan_time = 1. / config<double, 1>(model, instance, "update_rate")[0];
    msg.ranges.resize(width);
  } else {
    sensor.cloud = std::make_unique<realtime_tools::RealtimePublisher<Cloud>>(
      node->create_publisher<Cloud>(topic, 1));
    auto &msg = sensor.cloud->msg_;
    msg.header.frame_id = frame;
    msg.height = height;
    msg.width = width;
    msg.is_bigendian = __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__;
    msg.is_dense = false;
    using Field = sensor_msgs::msg::PointField;
    sensor_msgs::PointCloud2Modifier(msg).setPointCloud2Fields(
      3, "x", 1, Field::FLOAT32, "y", 1, Field::FLOAT32, "z", 1, Field::FLOAT32);

    sensor.directions.reserve(model->sensor_dim[index]);
    for (int row = 0; row < height; ++row) {
      const auto pitch = beam_angle(elevation, row, height);
      for (int col = 0; col < width; ++col) {
        const auto yaw = beam_angle(azimuth, col, width);
        sensor.directions.push_back({
          static_cast<float>(std::cos(yaw) * std::cos(pitch)),
          static_cast<float>(std::sin(yaw) * std::cos(pitch)),
          static_cast<float>(std::sin(pitch))});
      }
    }
  }
  RCLCPP_INFO(node->get_logger(), "Lidar '%s' publishing %d x %d samples on %s in %s (range noise sigma=%.6g m, seed=%lld)",
    name, width, height, topic.c_str(), frame.c_str(), sigma, static_cast<long long>(seed));
  return sensor;
}
}  // namespace

class GpuLidarPublisher : public mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase
{
public:
  bool init(rclcpp::Node::SharedPtr node, const mjModel *model, mjData *) override
  {
    sensors_.clear();
    try {
      for (int i = 0; i < model->nsensor; ++i) {
        if (model->sensor_type[i] != mjSENS_PLUGIN) {
          continue;
        }
        const auto *plugin = mjp_getPluginAtSlot(model->plugin[model->sensor_plugin[i]]);
        if (plugin && std::string_view(plugin->name) == sensor_plugin()) {
          sensors_.push_back(create_sensor(node, model, i));
        }
      }
    } catch (const std::exception &error) {
      RCLCPP_ERROR(node->get_logger(), "Lidar publisher: %s", error.what());
      sensors_.clear();
      return false;
    }
    return true;
  }

  void update_write(const mjModel *, mjData *data) override
  {
    for (auto &sensor : sensors_) {
      const double stamp = data->plugin_state[sensor.stamp_address];
      if (!(stamp > 0) || stamp == sensor.last_stamp) {
        continue;
      }
      const auto time = rclcpp::Time(static_cast<int64_t>(std::llround(stamp * 1e9)), RCL_ROS_TIME);
      const auto *ranges = data->sensordata + sensor.ranges_address;
      if (sensor.scan && sensor.scan->trylock()) {
        auto &msg = sensor.scan->msg_;
        msg.header.stamp = time;
        sensor.noise->begin_scan(time.nanoseconds());
        for (auto &range : msg.ranges) {
          range = static_cast<float>(sensor.noise->apply(*ranges++, sensor.min_range, sensor.max_range));
        }
        sensor.scan->unlockAndPublish();
      } else if (sensor.cloud && sensor.cloud->trylock()) {
        auto &msg = sensor.cloud->msg_;
        msg.header.stamp = time;
        sensor.noise->begin_scan(time.nanoseconds());
        sensor_msgs::PointCloud2Iterator<float> xyz(msg, "x");
        for (const auto &direction : sensor.directions) {
          const double measured = sensor.noise->apply(*ranges++, sensor.min_range, sensor.max_range);
          const float distance = measured >= 0. ? static_cast<float>(measured) :
            std::numeric_limits<float>::quiet_NaN();
          for (int axis = 0; axis < 3; ++axis) {
            xyz[axis] = distance * direction[axis];
          }
          ++xyz;
        }
        sensor.cloud->unlockAndPublish();
      } else {
        continue;
      }
      sensor.last_stamp = stamp;
    }
  }

  void cleanup() override { sensors_.clear(); }

protected:
  virtual std::string_view sensor_plugin() const { return gpu_lidar::plugin_name; }

private:
  std::vector<Sensor> sensors_;
};
// The pinned CPU scanner uses the same range array, plugin-state acquisition
// stamp and endpoint-inclusive angle convention. Keep its raycaster unchanged.
class CpuLidarPublisher : public GpuLidarPublisher
{
protected:
  std::string_view sensor_plugin() const override { return "mujoco.plugin.lidar"; }
};
}  // namespace hsky_mujoco

PLUGINLIB_EXPORT_CLASS(hsky_mujoco::GpuLidarPublisher, mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase)

PLUGINLIB_EXPORT_CLASS(hsky_mujoco::CpuLidarPublisher, mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase)
