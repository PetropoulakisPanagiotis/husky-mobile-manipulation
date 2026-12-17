/*               _
 _ __ ___   ___ | | __ _
| '_ ` _ \ / _ \| |/ _` | Modular Optimization framework for
| | | | | | (_) | | (_| | Localization and mApping (MOLA)
|_| |_| |_|\___/|_|\__,_| https://github.com/MOLAorg/mola

 A repertory of multi primitive-to-primitive (MP2P) ICP algorithms
 and map building tools. mp2p_icp is part of MOLA.

 Copyright (C) 2018-2026 Jose Luis Blanco, University of Almeria,
                         and individual contributors.
 SPDX-License-Identifier: BSD-3-Clause
*/

/**
 * @file   test-mp2p_icp_algos.cpp
 * @brief  Load an ICP pipeline from inline YAML
 * @author Jose Luis Blanco Claraco
 * @date   May 12, 2019
 */

#include <mp2p_icp/icp_pipeline_from_yaml.h>
#include <mrpt/core/exceptions.h>

#include <exception>
#include <iostream>

namespace
{
void test_load_icp_from_yaml()
{
    constexpr const char* yaml_content = R"(
# YAML configuration file for use with the CLI tool icp-run or
# programmatically from function mp2p_icp::icp_pipeline_from_yaml()
#
class_name: mp2p_icp::ICP

# See: mp2p_icp::Parameter
params:
  maxIterations: 100
  minAbsStep_trans: 1e-4
  minAbsStep_rot: 1e-4

  debugPrintIterationProgress: true  # Print progress
  #generateDebugFiles: true
  #debugFileNameFormat: "icp-run-$LOCAL_ID$LOCAL_LABEL-to-$GLOBAL_ID$GLOBAL_LABEL.icplog"
  #saveIterationDetails: true
  #decimationIterationDetails: 10

solvers:
  - class: mp2p_icp::Solver_Horn
    params:
      ~

# Sequence of one or more pairs (class, params) defining mp2p_icp::Matcher
# instances to pair geometric entities between pointclouds.
matchers:
  - class: mp2p_icp::Matcher_Points_DistanceThreshold
    params:
      threshold: 0.15
      thresholdAngularDeg: 0
      #pairingsPerPoint: 1
      #
      # If "pointLayerMatches" is not defined, layers will be matched against
      # those with the same name in both maps:
      #pointLayerMatches:
      #  - {global: "2d_lidar", local: "2d_lidar", weight: 1.0}

quality:
  - class: mp2p_icp::QualityEvaluator_PairedRatio
    params:
      ~  # none required
    )";

    auto [icp, icpParams] =
        mp2p_icp::icp_pipeline_from_yaml(mrpt::containers::yaml::FromText(yaml_content));

    ASSERT_EQUAL_(icp->matchers().size(), 1UL);
    ASSERT_EQUAL_(icp->quality_evaluators().size(), 1UL);
    ASSERT_EQUAL_(icp->solvers().size(), 1UL);

    ASSERT_EQUAL_(icpParams.maxIterations, 100UL);
}

}  // namespace

int main([[maybe_unused]] int argc, [[maybe_unused]] char** argv)
{
    try
    {
        test_load_icp_from_yaml();
    }
    catch (std::exception& e)
    {
        std::cerr << mrpt::exception_to_str(e) << "\n";
        return 1;
    }
}
