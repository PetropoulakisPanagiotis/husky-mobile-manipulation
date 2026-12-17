#pragma once
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

namespace husky_lattice {
constexpr double PI = 3.14159265358979323846264338327950288;
constexpr double TAU = 2.0 * PI;
inline double wrap(double angle) { return std::atan2(std::sin(angle), std::cos(angle)); }
struct Pose { double x{0.0}, y{0.0}, yaw{0.0}; };
struct Rectangle {
  double front{0.550}, rear{0.660}, half_width{0.405}, padding{0.025};
  bool valid() const {
    return std::isfinite(front) && std::isfinite(rear) &&
      std::isfinite(half_width) && std::isfinite(padding) &&
      front > 0 && rear > 0 && half_width > 0 && padding >= 0;
  }
};
struct Grid {
  int width{0}, height{0};
  double resolution{0.0}, origin_x{0.0}, origin_y{0.0}, origin_yaw{0.0};
  std::vector<std::int8_t> values;
  int occupied_threshold{50};
  bool unknown_is_obstacle{true};
  bool valid() const {
    return width>0 && height>0 && width<=100000 && height<=100000 &&
      std::isfinite(resolution) && resolution>0 &&
      std::isfinite(origin_x) && std::isfinite(origin_y) && std::isfinite(origin_yaw) &&
      occupied_threshold>=1 && occupied_threshold<=100 &&
      static_cast<std::size_t>(width)*static_cast<std::size_t>(height)==values.size();
  }
  std::pair<double,double> grid_coordinates(double x,double y) const {
    const double dx=x-origin_x, dy=y-origin_y;
    const double c=std::cos(origin_yaw), s=std::sin(origin_yaw);
    return {(c*dx+s*dy)/resolution,(-s*dx+c*dy)/resolution};
  }
  std::optional<std::pair<int,int>> cell(double x,double y) const {
    if (!valid() || !std::isfinite(x) || !std::isfinite(y)) return {};
    const auto xy=grid_coordinates(x,y);
    if (xy.first<0 || xy.second<0 || xy.first>=width || xy.second>=height) return {};
    return std::pair<int,int>{static_cast<int>(std::floor(xy.first)),static_cast<int>(std::floor(xy.second))};
  }
  bool blocked(int x,int y) const {
    if (x<0 || y<0 || x>=width || y>=height) return true;
    const auto v=values[static_cast<std::size_t>(y)*width+x];
    return v>=occupied_threshold || (v<0 && unknown_is_obstacle);
  }
};
}  // namespace husky_lattice
