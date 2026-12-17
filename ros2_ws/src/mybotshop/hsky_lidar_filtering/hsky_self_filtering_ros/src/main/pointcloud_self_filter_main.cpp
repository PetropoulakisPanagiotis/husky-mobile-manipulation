// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#include "node/self_filter_node_host.hpp"

int main(int argc, char ** argv)
{
  return robot_self_filter_ros::runSelfFilter(
    argc, argv, robot_self_filter_ros::makePointCloudFrontend, "pointcloud_self_filter_node");
}
