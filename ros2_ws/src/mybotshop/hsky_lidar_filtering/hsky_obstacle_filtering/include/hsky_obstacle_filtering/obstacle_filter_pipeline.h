// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#pragma once

#include <array>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "hsky_obstacle_filtering/algorithms/centroid_voxel_downsampler.h"
#include "hsky_obstacle_filtering/algorithms/roi_height_filter.h"

namespace hsky_obstacle_filtering
{

struct ObstacleFilterConfig
{
  // Required shared robot-envelope bounds, already including SelfFilter Margin.
  // This pipeline does not own robot dimensions or apply further Padding.
  std::array<double, 3> robot_envelope_min {{0.0, 0.0, 0.0}};
  std::array<double, 3> robot_envelope_max {{0.0, 0.0, 0.0}};
  RoiHeightConfig roi_height;
  CentroidVoxelConfig voxel;
};

/// Post-Fusion XYZ processing in the fixed filter frame:
/// Robot Envelope Rejection -> ROI -> Height Filter -> Centroid Voxel.
class ObstacleFilterPipeline
{
public:
  using Cloud = pcl::PointCloud<pcl::PointXYZ>;

  explicit ObstacleFilterPipeline(const ObstacleFilterConfig & config);

  Cloud process(const Cloud & merged_cloud) const;

private:
  std::array<double, 3> robot_envelope_min_;
  std::array<double, 3> robot_envelope_max_;
  RoiHeightFilter roi_height_filter_;
  CentroidVoxelDownsampler<pcl::PointXYZ> centroid_voxel_;
};

}  // namespace hsky_obstacle_filtering
