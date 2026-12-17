#pragma once

#include <cstddef>
#include <limits>
#include <string>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

namespace robot_self_filter_ros
{
// Validate the PointCloud2 wire layout before PCL reads XYZ records from it.
// In addition to requiring one FLOAT32 x/y/z field, this rejects inconsistent
// point/row strides, truncated buffers, and all relevant size overflows.
inline bool isValidPointCloud2XyzLayout(const sensor_msgs::msg::PointCloud2 & cloud)
{
  if (cloud.height == 0U || cloud.point_step == 0U) {
    return false;
  }
  const std::size_t width = cloud.width;
  const std::size_t height = cloud.height;
  if (width > std::numeric_limits<std::size_t>::max() / cloud.point_step) {
    return false;
  }
  const std::size_t packed_row_size = width * cloud.point_step;
  if (cloud.row_step < packed_row_size ||
    cloud.row_step > std::numeric_limits<std::size_t>::max() / height ||
    cloud.data.size() != static_cast<std::size_t>(cloud.row_step) * height)
  {
    return false;
  }

  const auto has_one_valid_field = [&cloud](const std::string & name) {
      std::size_t matches = 0U;
      for (const auto & field : cloud.fields) {
        if (field.name != name) {
          continue;
        }
        if (field.datatype != sensor_msgs::msg::PointField::FLOAT32 ||
          field.count != 1U || field.offset > cloud.point_step ||
          cloud.point_step - field.offset < sizeof(float))
        {
          return false;
        }
        ++matches;
      }
      return matches == 1U;
    };
  return has_one_valid_field("x") && has_one_valid_field("y") &&
         has_one_valid_field("z");
}

}
