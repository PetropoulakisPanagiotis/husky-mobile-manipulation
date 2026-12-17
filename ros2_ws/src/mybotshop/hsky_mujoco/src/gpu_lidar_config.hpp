#pragma once

#include <mujoco/mujoco.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <sstream>
#include <stdexcept>
#include <string>

namespace hsky_mujoco::gpu_lidar
{
inline constexpr char plugin_name[] = "hsky.sensor.gpu_lidar";

template <typename T, std::size_t N>
std::array<T, N> config(const mjModel *model, int instance, const char *name)
{
  const char *text = mj_getPluginConfig(model, instance, name);
  std::istringstream input(text ? text : "");
  std::array<T, N> values{};
  for (auto &value : values) {
    if (!(input >> value) || !std::isfinite(value)) {
      throw std::runtime_error(std::string("invalid ") + name);
    }
  }
  if (!(input >> std::ws).eof()) {
    throw std::runtime_error(std::string("unexpected values in ") + name);
  }
  return values;
}
}  // namespace hsky_mujoco::gpu_lidar
