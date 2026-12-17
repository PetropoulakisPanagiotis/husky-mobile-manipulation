// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#pragma once

namespace robot_self_filter_ros
{

enum class PointType
{
  XYZ,
  XYZRGB,
  XYZIR,
  OUSTER,
  HESAI,
  ROBOSENSE,
  PANDAR,
};

constexpr const char * pointTypeName(const PointType point_type) noexcept
{
  switch (point_type) {
    case PointType::XYZ:
      return "xyz";
    case PointType::XYZRGB:
      return "xyzrgb";
    case PointType::XYZIR:
      return "xyzir";
    case PointType::OUSTER:
      return "ouster";
    case PointType::HESAI:
      return "hesai";
    case PointType::ROBOSENSE:
      return "robosense";
    case PointType::PANDAR:
      return "pandar";
  }
  return "unknown";
}

}  // namespace robot_self_filter_ros
