// Copyright 2026 MyBotShop Team
//
// Use of this source code is governed by a BSD-style
// license that can be found in the LICENSE file or at
// https://developers.google.com/open-source/licenses/bsd

#pragma once

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iterator>
#include <limits>
#include <stdexcept>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include <boost/endian/conversion.hpp>

namespace hsky_lidar_fusion
{

// Read the XYZ wire contract shared by Fusion and the Obstacle Filter ROS node.
inline void readPointCloud2Xyz(
  const sensor_msgs::msg::PointCloud2 & message, pcl::PointCloud<pcl::PointXYZ> & cloud)
{
  const std::size_t width = message.width;
  const std::size_t height = message.height;
  const std::size_t point_step = message.point_step;
  const std::size_t row_step = message.row_step;
  if (height == 0U || point_step == 0U ||
    width > std::numeric_limits<std::size_t>::max() / point_step ||
    row_step < width * point_step ||
    row_step > std::numeric_limits<std::size_t>::max() / height ||
    message.data.size() != row_step * height)
  {
    throw std::invalid_argument("Invalid PointCloud2 dimensions or data layout");
  }

  constexpr std::array<const char *, 3> xyz_fields{"x", "y", "z"};
  std::array<std::size_t, 3> offsets{};
  for (std::size_t axis = 0; axis < xyz_fields.size(); ++axis) {
    const auto is_coordinate = [&xyz_fields, axis](const auto & field) {
        return field.name == xyz_fields[axis];
      };
    const auto field = std::find_if(message.fields.begin(), message.fields.end(), is_coordinate);
    if (field == message.fields.end() ||
      std::find_if(std::next(field), message.fields.end(), is_coordinate) != message.fields.end() ||
      field->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
      field->count != 1U || field->offset > point_step ||
      point_step - field->offset < sizeof(float))
    {
      throw std::invalid_argument(
              "PointCloud2 must have exactly one valid float32 field per XYZ axis");
    }
    offsets[axis] = field->offset;
  }

  if (width == 0U) {
    pcl_conversions::toPCL(message.header, cloud.header);
    cloud.width = message.width;
    cloud.height = message.height;
    cloud.is_dense = message.is_dense;
    cloud.points.clear();
    return;
  }

  const bool native_is_bigendian = boost::endian::order::native == boost::endian::order::big;
  if (message.is_bigendian == native_is_bigendian) {
    pcl::fromROSMsg(message, cloud);
    return;
  }

  pcl_conversions::toPCL(message.header, cloud.header);
  cloud.width = message.width;
  cloud.height = message.height;
  cloud.is_dense = message.is_dense;
  cloud.points.clear();
  cloud.points.reserve(width * height);

  // PCL's conversion copies field bytes without translating the wire byte order.
  const auto read_float = [](const std::uint8_t * source) {
      std::uint32_t bits;
      std::memcpy(&bits, source, sizeof(bits));
      bits = boost::endian::endian_reverse(bits);
      float value;
      static_assert(sizeof(value) == sizeof(bits));
      std::memcpy(&value, &bits, sizeof(value));
      return value;
    };
  for (std::size_t row = 0; row < height; ++row) {
    for (std::size_t column = 0; column < width; ++column) {
      const auto * point = message.data.data() + row * row_step + column * point_step;
      cloud.points.emplace_back(
        read_float(point + offsets[0]), read_float(point + offsets[1]),
        read_float(point + offsets[2]));
    }
  }
}

}  // namespace hsky_lidar_fusion
