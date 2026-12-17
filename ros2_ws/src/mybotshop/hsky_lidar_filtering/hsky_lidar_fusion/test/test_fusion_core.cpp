// Copyright 2026 petropoulakis
//
// Use of this source code is governed by a BSD-style
// license that can be found in the LICENSE file or at
// https://developers.google.com/open-source/licenses/bsd

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <gtest/gtest.h>

#include <limits>
#include <iterator>

#include "hsky_lidar_fusion/fusion_core.hpp"

TEST(FusionCore, TransformsFiniteXyzAndConcatenatesWithoutFiltering)
{
  pcl::PointCloud<pcl::PointXYZ> source;
  source.points = {
    pcl::PointXYZ(1.0F, 2.0F, 3.0F),
    pcl::PointXYZ(std::numeric_limits<float>::quiet_NaN(), 0.0F, 0.0F),
  };
  source.width = 2U;
  source.height = 1U;
  source.is_dense = false;

  sensor_msgs::msg::PointCloud2 input;
  pcl::toROSMsg(source, input);
  input.header.frame_id = "ouster_frame";

  tf2::Transform transform = tf2::Transform::getIdentity();
  transform.setOrigin(tf2::Vector3(10.0, -1.0, 0.5));
  const auto ouster = hsky_lidar_fusion::transformFiniteCloud(input, transform);
  ASSERT_EQ(ouster->size(), 1U);
  EXPECT_FLOAT_EQ(ouster->front().x, 11.0F);
  EXPECT_FLOAT_EQ(ouster->front().y, 1.0F);
  EXPECT_FLOAT_EQ(ouster->front().z, 3.5F);

  pcl::PointCloud<pcl::PointXYZ> hokuyo;
  hokuyo.points = {pcl::PointXYZ(-2.0F, 0.0F, 0.2F)};
  hokuyo.width = 1U;
  hokuyo.height = 1U;
  hokuyo.is_dense = true;

  const rclcpp::Time newer_stamp(42, 123U, RCL_ROS_TIME);
  const auto output = hsky_lidar_fusion::concatenateClouds(
    *ouster, hokuyo, newer_stamp, "base_footprint");
  EXPECT_EQ(output.header.frame_id, "base_footprint");
  EXPECT_EQ(rclcpp::Time(output.header.stamp), newer_stamp);

  pcl::PointCloud<pcl::PointXYZ> decoded;
  pcl::fromROSMsg(output, decoded);
  ASSERT_EQ(decoded.size(), 2U);
  EXPECT_FLOAT_EQ(decoded[0].x, 11.0F);
  EXPECT_FLOAT_EQ(decoded[1].x, -2.0F);
}

TEST(FusionCore, PreservesNearDuplicatesGroundAndDistantPointsForDownstreamCleanup)
{
  pcl::PointCloud<pcl::PointXYZ> source;
  source.points = {
    pcl::PointXYZ(0.0F, 0.0F, -0.4F),
    pcl::PointXYZ(0.001F, 0.0F, -0.4F),
    pcl::PointXYZ(100.0F, -100.0F, 30.0F),
    pcl::PointXYZ(0.0F, std::numeric_limits<float>::infinity(), 0.0F),
  };
  source.width = static_cast<std::uint32_t>(source.points.size());
  source.height = 1U;
  source.is_dense = false;

  sensor_msgs::msg::PointCloud2 input;
  pcl::toROSMsg(source, input);
  const auto transformed = hsky_lidar_fusion::transformFiniteCloud(
    input, tf2::Transform::getIdentity());
  ASSERT_EQ(transformed->size(), 3U);

  pcl::PointCloud<pcl::PointXYZ> empty;
  const auto output = hsky_lidar_fusion::concatenateClouds(
    *transformed, empty, rclcpp::Time(7, 0U, RCL_ROS_TIME), "base_footprint");
  ASSERT_EQ(output.fields.size(), 3U);
  EXPECT_EQ(output.fields[0].name, "x");
  EXPECT_EQ(output.fields[1].name, "y");
  EXPECT_EQ(output.fields[2].name, "z");
  EXPECT_EQ(output.width, 3U);
  EXPECT_EQ(output.height, 1U);
  EXPECT_TRUE(output.is_dense);

  pcl::PointCloud<pcl::PointXYZ> decoded;
  pcl::fromROSMsg(output, decoded);
  ASSERT_EQ(decoded.size(), 3U);
  EXPECT_FLOAT_EQ(decoded[0].z, -0.4F);
  EXPECT_FLOAT_EQ(decoded[1].x, 0.001F);
  EXPECT_FLOAT_EQ(decoded[2].x, 100.0F);
}


TEST(FusionCore, DecodesBothByteOrdersInOrganizedCloudsWithRowPadding)
{
  sensor_msgs::msg::PointCloud2 input;
  input.header.frame_id = "base_footprint";
  input.width = 1U;
  input.height = 2U;
  input.point_step = 12U;
  input.row_step = 16U;
  input.is_dense = true;
  input.is_bigendian = true;
  for (const auto * name : {"x", "y", "z"}) {
    sensor_msgs::msg::PointField field;
    field.name = name;
    field.datatype = sensor_msgs::msg::PointField::FLOAT32;
    field.count = 1U;
    field.offset = input.fields.size() * sizeof(float);
    input.fields.push_back(field);
  }
  input.data = {
    0x3f, 0x80, 0, 0, 0xc0, 0x00, 0, 0, 0x3e, 0x80, 0, 0, 1, 2, 3, 4,
    0x40, 0x40, 0, 0, 0x40, 0x80, 0, 0, 0x3f, 0x00, 0, 0, 5, 6, 7, 8,
  };
  const auto big = hsky_lidar_fusion::transformFiniteCloud(input, tf2::Transform::getIdentity());
  ASSERT_EQ(big->size(), 2U);
  EXPECT_FLOAT_EQ((*big)[0].x, 1.0F);
  EXPECT_FLOAT_EQ((*big)[0].y, -2.0F);
  EXPECT_FLOAT_EQ((*big)[0].z, 0.25F);
  EXPECT_FLOAT_EQ((*big)[1].x, 3.0F);
  EXPECT_FLOAT_EQ((*big)[1].y, 4.0F);
  EXPECT_FLOAT_EQ((*big)[1].z, 0.5F);

  input.is_bigendian = false;
  for (std::size_t row = 0; row < input.height; ++row) {
    for (const auto & field : input.fields) {
      const auto begin = std::next(input.data.begin(), row * input.row_step + field.offset);
      std::reverse(begin, begin + sizeof(float));
    }
  }
  const auto little = hsky_lidar_fusion::transformFiniteCloud(
    input, tf2::Transform::getIdentity());
  ASSERT_EQ(little->size(), big->size());
  for (std::size_t index = 0; index < big->size(); ++index) {
    EXPECT_FLOAT_EQ((*little)[index].x, (*big)[index].x);
    EXPECT_FLOAT_EQ((*little)[index].y, (*big)[index].y);
    EXPECT_FLOAT_EQ((*little)[index].z, (*big)[index].z);
  }
}

TEST(FusionCore, RejectsMalformedXyzLayout)
{
  sensor_msgs::msg::PointCloud2 input;
  input.width = 1U;
  input.height = 1U;
  input.point_step = 12U;
  input.row_step = 12U;
  EXPECT_THROW(
    hsky_lidar_fusion::transformFiniteCloud(
      input, tf2::Transform::getIdentity()), std::invalid_argument);
}


TEST(FusionCore, AcceptsAnEmptyUnorganizedCloud)
{
  pcl::PointCloud<pcl::PointXYZ> source;
  source.width = 0U;
  source.height = 1U;

  sensor_msgs::msg::PointCloud2 message;
  pcl::toROSMsg(source, message);
  ASSERT_EQ(message.height, 1U);
  ASSERT_EQ(message.width, 0U);
  ASSERT_EQ(message.row_step, 0U);
  for (bool bigendian : {false, true}) {
    message.is_bigendian = bigendian;
    const auto decoded = hsky_lidar_fusion::transformFiniteCloud(
      message, tf2::Transform::getIdentity());
    EXPECT_TRUE(decoded->empty());
    EXPECT_EQ(decoded->height, 1U);
    EXPECT_EQ(decoded->width, 0U);
  }
}
