// SPDX-License-Identifier: BSD-3-Clause
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "hsky_obstacle_filtering/obstacle_filter_pipeline.h"

namespace
{
using hsky_obstacle_filtering::ObstacleFilterConfig;
using hsky_obstacle_filtering::ObstacleFilterPipeline;

TEST(ObstacleFilterPipeline, RemovesEnvelopeRoiAndHeightBeforeVoxelPopulationCheck)
{
  ObstacleFilterConfig config;
  config.robot_envelope_min = {{-0.5, -0.5, 0.0}};
  config.robot_envelope_max = {{0.5, 0.5, 0.5}};
  config.roi_height.roi_max = {{3.0, 3.0, 2.5}};
  config.roi_height.max_height = 1.0;
  config.voxel.leaf_size = 1.0;
  config.voxel.min_points = 2U;
  ObstacleFilterPipeline pipeline(config);
  pcl::PointCloud<pcl::PointXYZ> cloud;
  cloud.header.frame_id = "base_footprint";
  cloud.header.stamp = 123U;
  cloud.points = {
    pcl::PointXYZ(0.4F, 0.0F, 0.2F),  // Envelope; must not populate the next point's cell.
    pcl::PointXYZ(0.6F, 0.0F, 0.2F),
    pcl::PointXYZ(3.0F, 0.0F, 0.2F),  // Closed ROI boundary; only one accepted in this cell.
    pcl::PointXYZ(3.1F, 0.0F, 0.2F),  // Outside ROI.
    pcl::PointXYZ(2.0F, 0.0F, 1.0F),  // Closed height boundary; likewise a singleton.
    pcl::PointXYZ(2.0F, 0.0F, 1.1F),  // Above height, in the same Voxel.
    pcl::PointXYZ(1.1F, 0.0F, 0.8F),
    pcl::PointXYZ(1.3F, 0.0F, 0.9F),
    pcl::PointXYZ(std::numeric_limits<float>::quiet_NaN(), 0.0F, 0.5F)};
  const auto result = pipeline.process(cloud);
  ASSERT_EQ(result.size(), 1U);
  EXPECT_FLOAT_EQ(result[0].x, 1.2F);
  EXPECT_FLOAT_EQ(result[0].z, 0.85F);
  EXPECT_EQ(result.header.frame_id, cloud.header.frame_id);
  EXPECT_EQ(result.header.stamp, cloud.header.stamp);
  EXPECT_EQ(result.width, 1U);
  EXPECT_EQ(result.height, 1U);
  EXPECT_TRUE(result.is_dense);
}

TEST(ObstacleFilterPipeline, RejectsClosedEnvelopeFacesAndDoesNotAddPadding)
{
  ObstacleFilterConfig config;
  config.robot_envelope_min = {{-0.5, -0.5, -0.5}};
  config.robot_envelope_max = {{0.5, 0.5, 0.5}};
  config.roi_height.roi_enabled = false;
  config.roi_height.height_enabled = false;
  config.voxel.enabled = false;
  ObstacleFilterPipeline pipeline(config);
  pcl::PointCloud<pcl::PointXYZ> cloud;
  const float outside = std::nextafter(0.5F, 1.0F);
  cloud.points = {
    pcl::PointXYZ(-0.5F, 0.0F, 0.0F), pcl::PointXYZ(0.5F, 0.0F, 0.0F),
    pcl::PointXYZ(0.0F, -0.5F, 0.0F), pcl::PointXYZ(0.0F, 0.5F, 0.0F),
    pcl::PointXYZ(0.0F, 0.0F, -0.5F), pcl::PointXYZ(0.0F, 0.0F, 0.5F),
    pcl::PointXYZ(outside, 0.0F, 0.0F), pcl::PointXYZ(-outside, 0.0F, 0.0F)};
  const auto result = pipeline.process(cloud);
  ASSERT_EQ(result.size(), 2U);
  EXPECT_FLOAT_EQ(result[0].x, outside);
  EXPECT_FLOAT_EQ(result[1].x, -outside);
}

TEST(ObstacleFilterPipeline, DisabledFilterStagesKeepFiniteOutsidePointsInInputOrder)
{
  ObstacleFilterConfig config;
  config.robot_envelope_min = {{-0.5, -0.5, 0.0}};
  config.robot_envelope_max = {{0.5, 0.5, 0.5}};
  config.roi_height.roi_enabled = false;
  config.roi_height.roi_min[0] = std::numeric_limits<double>::quiet_NaN();
  config.roi_height.height_enabled = false;
  config.roi_height.min_height = std::numeric_limits<double>::quiet_NaN();
  config.voxel.enabled = false;
  config.voxel.leaf_size = std::numeric_limits<double>::quiet_NaN();
  config.voxel.min_points = 0U;
  ObstacleFilterPipeline pipeline(config);
  pcl::PointCloud<pcl::PointXYZ> cloud;
  cloud.points = {
    pcl::PointXYZ(100.0F, 0.0F, 10.0F), pcl::PointXYZ(-100.0F, 0.0F, -10.0F),
    pcl::PointXYZ(0.0F, 0.0F, 0.2F),
    pcl::PointXYZ(0.0F, std::numeric_limits<float>::infinity(), 0.0F)};
  const auto result = pipeline.process(cloud);
  ASSERT_EQ(result.size(), 2U);
  EXPECT_FLOAT_EQ(result[0].x, 100.0F);
  EXPECT_FLOAT_EQ(result[1].x, -100.0F);
}

TEST(ObstacleFilterPipeline, RequiresFiniteNonDegenerateSharedEnvelope)
{
  ObstacleFilterConfig config;
  EXPECT_THROW((ObstacleFilterPipeline{config}), std::invalid_argument);
  config.robot_envelope_min = {{-0.5, -0.5, 0.0}};
  config.robot_envelope_max = {{0.5, 0.5, 0.5}};
  EXPECT_NO_THROW((ObstacleFilterPipeline{config}));
  config.robot_envelope_max[0] = std::numeric_limits<double>::infinity();
  EXPECT_THROW((ObstacleFilterPipeline{config}), std::invalid_argument);
}
}  // namespace
