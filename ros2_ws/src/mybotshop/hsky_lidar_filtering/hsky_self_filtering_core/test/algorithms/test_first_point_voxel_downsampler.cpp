// SPDX-License-Identifier: BSD-3-Clause
#include <gtest/gtest.h>

#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <tf2/LinearMath/Transform.h>

#include "hsky_self_filtering_core/algorithms/first_point_voxel_downsampler.h"

namespace
{
using robot_self_filter_pipeline::FirstPointVoxelConfig;
using robot_self_filter_pipeline::FirstPointVoxelDownsampler;

TEST(FirstPointVoxelDownsampler, KeepsFirstOriginalIndexAndRejectsSparseCells)
{
  FirstPointVoxelConfig config;
  config.leaf_size = 1.0;
  FirstPointVoxelDownsampler filter(config);
  pcl::PointCloud<pcl::PointXYZ> cloud;
  cloud.points = {
    pcl::PointXYZ(1.1F, 0.0F, 0.0F), pcl::PointXYZ(1.2F, 0.0F, 0.0F),
    pcl::PointXYZ(-0.2F, 0.0F, 0.0F), pcl::PointXYZ(-0.1F, 0.0F, 0.0F),
    pcl::PointXYZ(2.1F, 0.0F, 0.0F)};
  const auto mask = filter.selectMask(cloud, tf2::Transform::getIdentity(), {1, 1, 1, 1, 1});
  EXPECT_EQ(mask, (std::vector<std::uint8_t>{1, 0, 1, 0, 0}));
  // The mask addresses input order, not the sorted map order of negative cells.
  EXPECT_FLOAT_EQ(cloud[0].x, 1.1F);
  EXPECT_FLOAT_EQ(cloud[2].x, -0.2F);
}

TEST(FirstPointVoxelDownsampler, CountsOnlyPointsAcceptedByFinalSelfFilterMask)
{
  FirstPointVoxelConfig config;
  config.leaf_size = 1.0;
  FirstPointVoxelDownsampler filter(config);
  pcl::PointCloud<pcl::PointXYZ> cloud;
  cloud.points = {pcl::PointXYZ(0.1F, 0.0F, 0.0F), pcl::PointXYZ(0.2F, 0.0F, 0.0F)};
  EXPECT_EQ(
    filter.selectMask(cloud, tf2::Transform::getIdentity(), {0, 1}),
    (std::vector<std::uint8_t>{0, 0}));
}

TEST(FirstPointVoxelDownsampler, AnchorsGridInFilterFrameWithoutChangingSource)
{
  FirstPointVoxelConfig config;
  config.leaf_size = 1.0;
  FirstPointVoxelDownsampler filter(config);
  pcl::PointCloud<pcl::PointXYZ> cloud;
  cloud.points = {
    pcl::PointXYZ(0.8F, 0.0F, 0.0F), pcl::PointXYZ(0.9F, 0.0F, 0.0F),
    pcl::PointXYZ(1.0F, 0.0F, 0.0F), pcl::PointXYZ(1.1F, 0.0F, 0.0F)};
  auto transform = tf2::Transform::getIdentity();
  transform.setOrigin(tf2::Vector3(0.15, 0.0, 0.0));
  EXPECT_EQ(
    filter.selectMask(cloud, transform, {1, 1, 1, 1}),
    (std::vector<std::uint8_t>{0, 1, 0, 0}));
  EXPECT_FLOAT_EQ(cloud[1].x, 0.9F);
}

TEST(FirstPointVoxelDownsampler, RetainsDoubleTransformArithmeticAtCellBoundary)
{
  FirstPointVoxelConfig config;
  config.leaf_size = 1.0;
  FirstPointVoxelDownsampler filter(config);
  pcl::PointCloud<pcl::PointXYZ> cloud;
  cloud.points = {pcl::PointXYZ(1.0F, 0.0F, 0.0F), pcl::PointXYZ(0.5F, 0.0F, 0.0F)};
  auto transform = tf2::Transform::getIdentity();
  transform.setOrigin(tf2::Vector3(-1.0e-9, 0.0, 0.0));
  // A float canonical cloud rounds the first transformed X back to 1.0 and
  // would split these points into different cells. Direct double TF must not.
  EXPECT_EQ(
    filter.selectMask(cloud, transform, {1, 1}),
    (std::vector<std::uint8_t>{1, 0}));
}

TEST(FirstPointVoxelDownsampler, SkipsNonFiniteAndUnrepresentableCoordinates)
{
  FirstPointVoxelConfig config;
  config.min_points = 1U;
  FirstPointVoxelDownsampler filter(config);
  pcl::PointCloud<pcl::PointXYZ> cloud;
  cloud.points = {
    pcl::PointXYZ(0.1F, 0.0F, 0.0F),
    pcl::PointXYZ(std::numeric_limits<float>::quiet_NaN(), 0.0F, 0.0F),
    pcl::PointXYZ(std::numeric_limits<float>::infinity(), 0.0F, 0.0F),
    pcl::PointXYZ(std::numeric_limits<float>::max(), 0.0F, 0.0F)};
  EXPECT_EQ(
    filter.selectMask(cloud, tf2::Transform::getIdentity(), {1, 1, 1, 1}),
    (std::vector<std::uint8_t>{1, 0, 0, 0}));
  EXPECT_TRUE(filter.selectMask(
    pcl::PointCloud<pcl::PointXYZ>{}, tf2::Transform::getIdentity(), {}).empty());
  EXPECT_THROW(filter.selectMask(cloud, tf2::Transform::getIdentity(), {1}), std::invalid_argument);
}

}  // namespace
