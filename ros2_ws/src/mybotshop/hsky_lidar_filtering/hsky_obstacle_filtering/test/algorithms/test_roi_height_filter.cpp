// SPDX-License-Identifier: BSD-3-Clause
#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>

#include <pcl/point_types.h>

#include "hsky_obstacle_filtering/algorithms/roi_height_filter.h"

namespace
{
using hsky_obstacle_filtering::RoiHeightConfig;
using hsky_obstacle_filtering::RoiHeightFilter;

TEST(RoiHeightFilter, KeepsClosedRoiAndHeightBoundaries)
{
  RoiHeightConfig config;
  config.roi_min = {{-1.0, -1.0, -1.0}};
  config.roi_max = {{2.0, 2.0, 2.0}};
  config.min_height = 0.25;
  config.max_height = 1.0;
  RoiHeightFilter filter(config);

  EXPECT_TRUE(filter.accepts(pcl::PointXYZ(-1.0F, -1.0F, 0.25F)));
  EXPECT_TRUE(filter.accepts(pcl::PointXYZ(2.0F, 2.0F, 1.0F)));
  EXPECT_FALSE(filter.accepts(pcl::PointXYZ(-1.01F, 0.0F, 0.5F)));
  EXPECT_FALSE(filter.accepts(pcl::PointXYZ(0.0F, 2.01F, 0.5F)));
  EXPECT_FALSE(filter.accepts(pcl::PointXYZ(0.0F, 0.0F, 0.24F)));
  EXPECT_FALSE(filter.accepts(pcl::PointXYZ(0.0F, 0.0F, 1.01F)));
}

TEST(RoiHeightFilter, RoiAndHeightCanBeDisabledIndependently)
{
  RoiHeightConfig config;
  config.roi_enabled = false;
  RoiHeightFilter height_only(config);
  EXPECT_TRUE(height_only.accepts(pcl::PointXYZ(100.0F, -100.0F, 0.5F)));
  EXPECT_FALSE(height_only.accepts(pcl::PointXYZ(0.0F, 0.0F, 3.0F)));

  config.roi_enabled = true;
  config.height_enabled = false;
  RoiHeightFilter roi_only(config);
  EXPECT_TRUE(roi_only.accepts(pcl::PointXYZ(0.0F, 0.0F, -0.5F)));
  EXPECT_FALSE(roi_only.accepts(pcl::PointXYZ(6.0F, 0.0F, 0.5F)));
}

TEST(RoiHeightFilter, NonFinitePointsNeverPassDisabledStages)
{
  RoiHeightConfig config;
  config.roi_enabled = false;
  config.height_enabled = false;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  config.roi_min[0] = nan;
  config.roi_max[0] = -std::numeric_limits<double>::infinity();
  config.min_height = nan;
  config.max_height = nan;
  RoiHeightFilter filter(config);

  EXPECT_TRUE(filter.accepts(pcl::PointXYZ(-100.0F, 0.0F, -10.0F)));
  EXPECT_TRUE(filter.accepts(pcl::PointXYZ(100.0F, 0.0F, 10.0F)));
  const float invalid[] = {
    std::numeric_limits<float>::quiet_NaN(),
    std::numeric_limits<float>::infinity(),
    -std::numeric_limits<float>::infinity()};
  for (const auto value : invalid) {
    EXPECT_FALSE(filter.accepts(pcl::PointXYZ(value, 0.0F, 0.5F)));
    EXPECT_FALSE(filter.accepts(pcl::PointXYZ(0.0F, value, 0.5F)));
    EXPECT_FALSE(filter.accepts(pcl::PointXYZ(0.0F, 0.0F, value)));
  }
}

TEST(RoiHeightFilter, ValidatesOnlyEnabledConfigurationAtConstruction)
{
  RoiHeightConfig config;
  config.roi_min[0] = config.roi_max[0];
  EXPECT_THROW((RoiHeightFilter{config}), std::invalid_argument);
  config.roi_enabled = false;
  EXPECT_NO_THROW((RoiHeightFilter{config}));

  config = RoiHeightConfig{};
  config.roi_max[1] = std::numeric_limits<double>::infinity();
  EXPECT_THROW((RoiHeightFilter{config}), std::invalid_argument);
  config = RoiHeightConfig{};
  config.min_height = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW((RoiHeightFilter{config}), std::invalid_argument);
  config.height_enabled = false;
  EXPECT_NO_THROW((RoiHeightFilter{config}));
  config = RoiHeightConfig{};
  config.max_height = config.min_height;
  EXPECT_THROW((RoiHeightFilter{config}), std::invalid_argument);
}
}  // namespace
