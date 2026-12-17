#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <iomanip>
#include <iostream>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>

#include "hsky_self_filtering_core/algorithms/filter_config.h"
#include "hsky_self_filtering_core/algorithms/filter_mask_calculator.h"
#include "hsky_self_filtering_core/algorithms/mask_filter.h"
#include "hsky_self_filtering_core/algorithms/check_group.h"
#include "hsky_self_filtering_core/algorithms/transform_provider.h"
#include "hsky_self_filtering_core/model/collision_body.h"
#include "hsky_self_filtering_core/model/model_source.h"

namespace
{

class BenchmarkTransformProvider : public robot_self_filter_pipeline::TransformProvider
{
public:
  bool lookupTransform(
    const std::string & /*target_frame*/,
    const std::string & source_frame,
    const robot_self_filter_pipeline::TimeStamp & /*time_stamp*/,
    tf2::Transform & out) const override
  {
    if (source_frame.empty()) {
      return false;
    }

    const std::size_t h = std::hash<std::string>{}(source_frame);
    const double a = static_cast<double>(h % 6283) / 1000.0;
    const double r = 0.8 + static_cast<double>((h >> 8) % 120) / 100.0;
    const double z = -0.4 + static_cast<double>((h >> 16) % 80) / 100.0;

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, a * 0.5);
    out = tf2::Transform(q, tf2::Vector3(r * std::cos(a), r * std::sin(a), z));
    return true;
  }
};

std::string makeUrdf(std::size_t link_count)
{
  std::ostringstream os;
  os << "<robot name='bench'>\n";
  os << "  <link name='base_link'/>\n";
  for (std::size_t i = 0; i < link_count; ++i) {
    const double sx = 0.25 + static_cast<double>(i % 5) * 0.02;
    const double sy = 0.18 + static_cast<double>(i % 3) * 0.03;
    const double sz = 0.12 + static_cast<double>(i % 7) * 0.015;
    os << "  <link name='link_" << i << "'>\n";
    os << "    <collision>\n";
    os << "      <origin xyz='0 0 0' rpy='0 0 0'/>\n";
    os << "      <geometry><box size='" << sx << " " << sy << " " << sz << "'/></geometry>\n";
    os << "    </collision>\n";
    os << "  </link>\n";
    os << "  <joint name='joint_" << i << "' type='fixed'>\n";
    os << "    <parent link='base_link'/>\n";
    os << "    <child link='link_" << i << "'/>\n";
    os << "    <origin xyz='0 0 0' rpy='0 0 0'/>\n";
    os << "  </joint>\n";
  }
  os << "</robot>\n";
  return os.str();
}

pcl::PointCloud<pcl::PointXYZ> makeCloud(std::size_t point_count)
{
  pcl::PointCloud<pcl::PointXYZ> cloud;
  cloud.points.resize(point_count);
  cloud.width = static_cast<uint32_t>(point_count);
  cloud.height = 1;
  cloud.is_dense = false;

  std::mt19937 rng(42u);
  std::uniform_real_distribution<float> xy_dist(-8.0f, 8.0f);
  std::uniform_real_distribution<float> z_dist(-3.0f, 3.0f);
  for (std::size_t i = 0; i < point_count; ++i) {
    cloud.points[i].x = xy_dist(rng);
    cloud.points[i].y = xy_dist(rng);
    cloud.points[i].z = z_dist(rng);
  }
  return cloud;
}

double msBetween(
  const std::chrono::steady_clock::time_point & start,
  const std::chrono::steady_clock::time_point & end)
{
  return std::chrono::duration<double, std::milli>(end - start).count();
}

}  // namespace

int main(int argc, char ** argv)
{
  std::size_t points = 500000;
  std::size_t links = 32;
  int iterations = 12;
  bool intersection_mode = true;

  for (int i = 1; i < argc; ++i) {
    const std::string arg(argv[i]);
    if (arg == "--points" && i + 1 < argc) {
      points = static_cast<std::size_t>(std::strtoull(argv[++i], nullptr, 10));
    } else if (arg == "--links" && i + 1 < argc) {
      links = static_cast<std::size_t>(std::strtoull(argv[++i], nullptr, 10));
    } else if (arg == "--iters" && i + 1 < argc) {
      iterations = std::atoi(argv[++i]);
    } else if (arg == "--mode" && i + 1 < argc) {
      const std::string mode(argv[++i]);
      intersection_mode = (mode == "intersection");
    } else {
      std::cerr <<
        "Usage: benchmark_self_filter [--points N] [--links N] [--iters N] [--mode containment|intersection]\n";
      return 2;
    }
  }

  robot_self_filter_model::LinkExpansions link_expansions;
  for (std::size_t i = 0; i < links; ++i) {
    robot_self_filter_geometry::GeometryExpansion geometry;
    geometry.generic_scale = 1.0;
    geometry.generic_padding = 0.02;
    geometry.box_scale = {{1.0, 1.0, 1.0}};
    geometry.box_padding = {{0.02, 0.02, 0.02}};
    link_expansions.emplace("link_" + std::to_string(i), geometry);
  }

  robot_self_filter_pipeline::FilterConfig cfg;
  cfg.mode = intersection_mode ?
    robot_self_filter_pipeline::FilterMode::Intersection :
    robot_self_filter_pipeline::FilterMode::Containment;
  cfg.keep_organized = false;
  cfg.removed_point_policy = robot_self_filter_pipeline::RemovedPointPolicy::NaN;
  cfg.invert = false;
  cfg.intersection.min_sensor_dist = 0.02;
  cfg.intersection.sensor_frame = intersection_mode ? "sensor_frame" : "";

  const std::string urdf = makeUrdf(links);
  BenchmarkTransformProvider tf_provider;
  auto collision_bodies_for_mask =
    robot_self_filter_model::buildCollisionBodiesFromLinkExpansions(
    urdf, link_expansions);
  auto collision_bodies_for_filter =
    robot_self_filter_model::buildCollisionBodiesFromLinkExpansions(
    urdf, link_expansions);
  robot_self_filter_pipeline::CheckGroup check_group(
    std::move(collision_bodies_for_mask));
  robot_self_filter_pipeline::FilterMaskCalculator<pcl::PointXYZ> mask_calculator(
    check_group);
  robot_self_filter_pipeline::MaskFilter<pcl::PointXYZ> mask_filter(
    std::move(collision_bodies_for_filter), cfg, tf_provider);

  pcl::PointCloud<pcl::PointXYZ> input_cloud = makeCloud(points);
  pcl::PointCloud<pcl::PointXYZ> output_cloud;
  std::vector<robot_self_filter_pipeline::MaskState> output_mask;

  const std::string frame_id = "base_link";
  const robot_self_filter_pipeline::TimeStamp time_stamp{123, 456};
  robot_self_filter_pipeline::FrameHeader frame_header;
  frame_header.frame_id = frame_id;
  frame_header.time_stamp = time_stamp;

  double mask_ms_total = 0.0;
  double pipeline_ms_total = 0.0;

  for (int i = 0; i < iterations; ++i) {
    const auto start_mask = std::chrono::steady_clock::now();
    check_group.updateFromTransforms(frame_id, time_stamp, tf_provider);
    if (intersection_mode) {
      robot_self_filter_pipeline::IntersectionFrameOptions options;
      options.sensor_frame = "sensor_frame";
      options.min_sensor_dist = cfg.intersection.min_sensor_dist;
      tf2::Transform sensor_transform;
      if (tf_provider.lookupTransform(
          frame_id, options.sensor_frame, time_stamp,
          sensor_transform))
      {
        options.origin = robot_self_filter_pipeline::SensorOriginType::Position;
        options.sensor_pos = sensor_transform.getOrigin();
      } else {
        options.origin = robot_self_filter_pipeline::SensorOriginType::None;
        options.origin_fallback_reason =
          robot_self_filter_pipeline::MaskFallbackReason::SensorTfLookupFailed;
      }
      mask_calculator.computeMask(input_cloud, options, output_mask);
    } else {
      mask_calculator.computeMask(input_cloud, output_mask);
    }
    const auto end_mask = std::chrono::steady_clock::now();
    mask_ms_total += msBetween(start_mask, end_mask);

    const auto start_pipeline = std::chrono::steady_clock::now();
    mask_filter.processFilter(frame_header, input_cloud, output_cloud, nullptr, nullptr);
    const auto end_pipeline = std::chrono::steady_clock::now();
    pipeline_ms_total += msBetween(start_pipeline, end_pipeline);
  }

  const double iters_d = static_cast<double>(iterations);
  const double mask_ms_avg = mask_ms_total / iters_d;
  const double pipeline_ms_avg = pipeline_ms_total / iters_d;
  const double points_d = static_cast<double>(points);
  const double mask_mpts = (points_d / 1.0e6) / (mask_ms_avg / 1000.0);
  const double pipeline_mpts = (points_d / 1.0e6) / (pipeline_ms_avg / 1000.0);

  std::cout << std::fixed << std::setprecision(3);
  std::cout << "mode=" << (intersection_mode ? "intersection" : "containment")
            << " links=" << links
            << " points=" << points
            << " iters=" << iterations << "\n";
  std::cout << "mask_avg_ms=" << mask_ms_avg
            << " mask_throughput_mpts_s=" << mask_mpts << "\n";
  std::cout << "pipeline_avg_ms=" << pipeline_ms_avg
            << " pipeline_throughput_mpts_s=" << pipeline_mpts
            << " out_points=" << output_cloud.points.size() << "\n";

  return 0;
}
