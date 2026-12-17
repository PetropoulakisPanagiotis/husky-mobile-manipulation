// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#pragma once

#include <cstdint>

#include <Eigen/Core>
#include <pcl/point_types.h>
#include <pcl/register_point_struct.h>

namespace robot_self_filter_ros
{

struct EIGEN_ALIGN16 PointXYZIR
{
  PCL_ADD_POINT4D;
  float intensity;
  float padding;
  std::uint16_t ring;
  std::uint16_t padding2;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

struct EIGEN_ALIGN16 PointOuster
{
  PCL_ADD_POINT4D;
  float intensity;
  std::uint32_t t;
  std::uint16_t reflectivity;
  std::uint16_t ring;
  std::uint16_t ambient;
  std::uint32_t range;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

struct EIGEN_ALIGN16 PointHesai
{
  PCL_ADD_POINT4D;
  float intensity;
  unsigned int time;
  std::uint16_t ring;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

struct EIGEN_ALIGN16 PointRobosense
{
  PCL_ADD_POINT4D;
  float intensity;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

struct EIGEN_ALIGN16 PointPandar
{
  PCL_ADD_POINT4D;
  float intensity;
  double timestamp;
  std::uint16_t ring;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

}  // namespace robot_self_filter_ros

POINT_CLOUD_REGISTER_POINT_STRUCT(
  robot_self_filter_ros::PointXYZIR,
  (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)(std::uint16_t, ring, ring))

POINT_CLOUD_REGISTER_POINT_STRUCT(
  robot_self_filter_ros::PointOuster,
  (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)(
    std::uint32_t, t,
    t)(std::uint16_t, reflectivity, reflectivity)(std::uint16_t, ring, ring)(
    std::uint16_t, ambient,
    ambient)(std::uint32_t, range, range))

POINT_CLOUD_REGISTER_POINT_STRUCT(
  robot_self_filter_ros::PointHesai,
  (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)(
    unsigned int, time,
    time)(std::uint16_t, ring, ring))

POINT_CLOUD_REGISTER_POINT_STRUCT(
  robot_self_filter_ros::PointRobosense,
  (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity))

POINT_CLOUD_REGISTER_POINT_STRUCT(
  robot_self_filter_ros::PointPandar,
  (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)(double, timestamp, timestamp)(
    std::uint16_t, ring,
    ring))
