// SPDX-License-Identifier: BSD-3-Clause
#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "hsky_obstacle_filtering/algorithms/centroid_voxel_downsampler.h"

namespace
{
using hsky_obstacle_filtering::CentroidVoxelConfig;
using hsky_obstacle_filtering::CentroidVoxelDownsampler;

TEST(CentroidVoxelDownsampler, AveragesXyzKeepsFirstOtherFieldsAndDropsSparseCells)
{
  CentroidVoxelConfig config;
  config.leaf_size = 1.0;
  config.min_points = 2U;
  CentroidVoxelDownsampler<pcl::PointXYZI> filter(config);
  pcl::PointCloud<pcl::PointXYZI> cloud;
  pcl::PointXYZI first{};
  first.x = 0.1F;
  first.y = 0.2F;
  first.z = 0.3F;
  first.intensity = 10.0F;
  pcl::PointXYZI second{};
  second.x = 0.3F;
  second.y = 0.4F;
  second.z = 0.5F;
  second.intensity = 20.0F;
  pcl::PointXYZI singleton{};
  singleton.x = 1.2F;
  singleton.intensity = 30.0F;
  cloud.points = {first, second, singleton};

  const auto result = filter.process(cloud);
  ASSERT_EQ(result.size(), 1U);
  EXPECT_FLOAT_EQ(result[0].x, 0.2F);
  EXPECT_FLOAT_EQ(result[0].y, 0.3F);
  EXPECT_FLOAT_EQ(result[0].z, 0.4F);
  EXPECT_FLOAT_EQ(result[0].intensity, 10.0F);
}

TEST(CentroidVoxelDownsampler, OutputFollowsGridKeyOrderIncludingNegativeCoordinates)
{
  CentroidVoxelConfig config;
  config.leaf_size = 1.0;
  CentroidVoxelDownsampler<pcl::PointXYZ> filter(config);
  pcl::PointCloud<pcl::PointXYZ> cloud;
  cloud.points = {
    pcl::PointXYZ(2.2F, 0.0F, 0.0F), pcl::PointXYZ(-0.1F, 0.0F, 0.0F),
    pcl::PointXYZ(0.2F, 0.0F, 0.0F)};
  const auto result = filter.process(cloud);
  ASSERT_EQ(result.size(), 3U);
  EXPECT_FLOAT_EQ(result[0].x, -0.1F);
  EXPECT_FLOAT_EQ(result[1].x, 0.2F);
  EXPECT_FLOAT_EQ(result[2].x, 2.2F);
}

TEST(CentroidVoxelDownsampler, DisabledVoxelKeepsInputOrderAndFinitePointsWithMetadata)
{
  CentroidVoxelConfig config;
  config.enabled = false;
  config.leaf_size = std::numeric_limits<double>::quiet_NaN();
  config.min_points = 0U;
  CentroidVoxelDownsampler<pcl::PointXYZ> filter(config);
  pcl::PointCloud<pcl::PointXYZ> cloud;
  cloud.header.frame_id = "base_footprint";
  cloud.header.stamp = 123U;
  cloud.sensor_origin_ = Eigen::Vector4f(1.0F, 2.0F, 3.0F, 0.0F);
  cloud.sensor_orientation_ = Eigen::Quaternionf(0.9F, 0.1F, 0.2F, 0.3F);
  cloud.points = {
    pcl::PointXYZ(5.0F, 0.0F, 5.0F),
    pcl::PointXYZ(std::numeric_limits<float>::quiet_NaN(), 0.0F, 0.5F),
    pcl::PointXYZ(0.0F, 0.0F, -5.0F),
    pcl::PointXYZ(0.0F, std::numeric_limits<float>::infinity(), 0.0F)};
  cloud.width = 2U;
  cloud.height = 2U;
  cloud.is_dense = false;
  const auto result = filter.process(cloud);
  ASSERT_EQ(result.size(), 2U);
  EXPECT_FLOAT_EQ(result[0].x, 5.0F);
  EXPECT_FLOAT_EQ(result[1].z, -5.0F);
  EXPECT_EQ(result.header.frame_id, cloud.header.frame_id);
  EXPECT_EQ(result.header.stamp, cloud.header.stamp);
  EXPECT_TRUE(result.sensor_origin_.isApprox(cloud.sensor_origin_));
  EXPECT_TRUE(result.sensor_orientation_.coeffs().isApprox(cloud.sensor_orientation_.coeffs()));
  EXPECT_EQ(result.width, 2U);
  EXPECT_EQ(result.height, 1U);
  EXPECT_TRUE(result.is_dense);
}

TEST(CentroidVoxelDownsampler, EnabledVoxelRejectsInvalidPointsAndPreservesEmptyMetadata)
{
  CentroidVoxelDownsampler<pcl::PointXYZ> filter(CentroidVoxelConfig{});
  pcl::PointCloud<pcl::PointXYZ> cloud;
  cloud.header.frame_id = "base_footprint";
  cloud.points = {pcl::PointXYZ(std::numeric_limits<float>::quiet_NaN(), 0.0F, 0.0F)};
  const auto result = filter.process(cloud);
  EXPECT_TRUE(result.empty());
  EXPECT_EQ(result.header.frame_id, cloud.header.frame_id);
  EXPECT_EQ(result.width, 0U);
  EXPECT_EQ(result.height, 1U);
  EXPECT_TRUE(result.is_dense);
  EXPECT_TRUE(filter.process(pcl::PointCloud<pcl::PointXYZ>{}).empty());
}

TEST(CentroidVoxelDownsampler, ValidatesEnabledConfigurationAndRejectsGridOverflow)
{
  CentroidVoxelConfig config;
  config.leaf_size = 0.0;
  EXPECT_THROW((CentroidVoxelDownsampler<pcl::PointXYZ>{config}), std::invalid_argument);
  config.leaf_size = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW((CentroidVoxelDownsampler<pcl::PointXYZ>{config}), std::invalid_argument);
  config.leaf_size = 0.05;
  config.min_points = 0U;
  EXPECT_THROW((CentroidVoxelDownsampler<pcl::PointXYZ>{config}), std::invalid_argument);
  config.enabled = false;
  EXPECT_NO_THROW((CentroidVoxelDownsampler<pcl::PointXYZ>{config}));

  CentroidVoxelDownsampler<pcl::PointXYZ> filter(CentroidVoxelConfig{});
  pcl::PointCloud<pcl::PointXYZ> cloud;
  cloud.points = {pcl::PointXYZ(std::numeric_limits<float>::max(), 0.0F, 0.0F)};
  EXPECT_THROW(filter.process(cloud), std::overflow_error);
}
}  // namespace
