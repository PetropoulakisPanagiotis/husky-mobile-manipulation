#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <queue>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "mrpt_nav_interfaces/srv/make_plan_to.hpp"
#include "mrpt_msgs/msg/waypoint.hpp"
#include "mrpt_msgs/msg/waypoint_sequence.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

using namespace std::chrono_literals;

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kSqrt2 = 1.41421356237309504880;
constexpr double kPlanarTiltToleranceRad = 5.0 * kPi / 180.0;

using SteadyClock = std::chrono::steady_clock;
using PlanningDeadline = SteadyClock::time_point;

bool deadline_exceeded(const PlanningDeadline & deadline)
{
  return SteadyClock::now() >= deadline;
}

double normalize_angle(double angle)
{
  while (angle > kPi) {
    angle -= 2.0 * kPi;
  }
  while (angle < -kPi) {
    angle += 2.0 * kPi;
  }
  return angle;
}

std::optional<double> quaternion_to_planar_yaw(
  const geometry_msgs::msg::Quaternion & q)
{
  if (!std::isfinite(q.x) || !std::isfinite(q.y) ||
      !std::isfinite(q.z) || !std::isfinite(q.w))
  {
    return std::nullopt;
  }

  const double norm_sq = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
  if (!std::isfinite(norm_sq) || norm_sq < 1.0e-12) {
    return std::nullopt;
  }

  const double inv_norm = 1.0 / std::sqrt(norm_sq);
  const double x = q.x * inv_norm;
  const double y = q.y * inv_norm;
  const double z = q.z * inv_norm;
  const double w = q.w * inv_norm;

  // Reject large roll/pitch: this planner is strictly planar.
  const double sinr_cosp = 2.0 * (w*x + y*z);
  const double cosr_cosp = 1.0 - 2.0 * (x*x + y*y);
  const double roll = std::atan2(sinr_cosp, cosr_cosp);

  const double sinp = 2.0 * (w*y - z*x);
  const double pitch =
    std::abs(sinp) >= 1.0 ?
    std::copysign(kPi / 2.0, sinp) :
    std::asin(sinp);

  if (std::abs(roll) > kPlanarTiltToleranceRad ||
      std::abs(pitch) > kPlanarTiltToleranceRad)
  {
    return std::nullopt;
  }

  const double siny_cosp = 2.0 * (w*z + x*y);
  const double cosy_cosp = 1.0 - 2.0 * (y*y + z*z);
  return normalize_angle(std::atan2(siny_cosp, cosy_cosp));
}

geometry_msgs::msg::Quaternion yaw_to_quaternion(double yaw)
{
  geometry_msgs::msg::Quaternion q;
  const double h = 0.5 * yaw;
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(h);
  q.w = std::cos(h);
  return q;
}

struct GridCell
{
  int x{0};
  int y{0};

  bool operator==(const GridCell & other) const
  {
    return x == other.x && y == other.y;
  }
};

struct WorldPoint
{
  double x{0.0};
  double y{0.0};
};

struct RobotPose2D
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

enum class RobotPoseStatus
{
  OK,
  TF_LOOKUP_FAILED,
  ZERO_TIMESTAMP,
  INVALID_TIMESTAMP_AGE,
  TF_TOO_OLD,
  TF_FROM_FUTURE,
  INVALID_TRANSLATION,
  INVALID_ORIENTATION
};

struct RobotPoseResult
{
  RobotPoseStatus status{RobotPoseStatus::TF_LOOKUP_FAILED};
  std::optional<RobotPose2D> pose;
  double tf_age_sec{std::numeric_limits<double>::quiet_NaN()};
  std::string detail;
};

const char * robot_pose_status_name(RobotPoseStatus status)
{
  switch (status) {
    case RobotPoseStatus::OK:
      return "OK";
    case RobotPoseStatus::TF_LOOKUP_FAILED:
      return "TF_LOOKUP_FAILED";
    case RobotPoseStatus::ZERO_TIMESTAMP:
      return "ZERO_TIMESTAMP";
    case RobotPoseStatus::INVALID_TIMESTAMP_AGE:
      return "INVALID_TIMESTAMP_AGE";
    case RobotPoseStatus::TF_TOO_OLD:
      return "TF_TOO_OLD";
    case RobotPoseStatus::TF_FROM_FUTURE:
      return "TF_FROM_FUTURE";
    case RobotPoseStatus::INVALID_TRANSLATION:
      return "INVALID_TRANSLATION";
    case RobotPoseStatus::INVALID_ORIENTATION:
      return "INVALID_ORIENTATION";
  }

  return "UNKNOWN";
}

struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

enum class FootprintCheckResult
{
  CLEAR,
  COLLISION,
  OUT_OF_BOUNDS,
  INVALID_GRID,
  INVALID_GEOMETRY,
  TIMED_OUT
};

struct QueueEntry
{
  std::size_t index{0};
  double f{0.0};
  double g{0.0};
};

struct QueueGreater
{
  bool operator()(const QueueEntry & a, const QueueEntry & b) const
  {
    if (a.f == b.f) {
      return a.g < b.g;  // Prefer larger g on ties.
    }
    return a.f > b.f;
  }
};

struct GridGeometry
{
  double resolution{0.0};
  double origin_x{0.0};
  double origin_y{0.0};
  double origin_yaw{0.0};
  double cos_origin{1.0};
  double sin_origin{0.0};
  int width{0};
  int height{0};
};

struct PlanResult
{
  bool success{false};
  std::string reason;
  std::vector<WorldPoint> points;
};

}  // namespace

class SimpleAStarPlannerNode final : public rclcpp::Node
{
public:
  SimpleAStarPlannerNode()
  : Node("simple_astar_planner_node")
  {
    global_frame_ = declare_parameter<std::string>("global_frame", "map");
    robot_frame_ = declare_parameter<std::string>("robot_frame", "base_footprint");

    grid_source_ = declare_parameter<std::string>("grid_source", "octomap");
    octomap_grid_topic_ = declare_parameter<std::string>(
      "octomap_grid_topic", "navigation/octomap/projected_map");
    mola_grid_topic_ = declare_parameter<std::string>(
      "mola_grid_topic", "mola/occupancy_grid");
    saved_grid_topic_ = declare_parameter<std::string>(
      "saved_grid_topic", "mrpt_map/map_gridmap");

    planner_service_ = declare_parameter<std::string>(
      "planner_service", "simple_astar_planner_node/make_plan_to");

    grid_max_age_sec_ = declare_parameter<double>("grid_max_age_sec", 2.0);
    robot_tf_max_age_sec_ = declare_parameter<double>("robot_tf_max_age_sec", 0.5);

    occupancy_threshold_ = declare_parameter<int>("occupancy_threshold", 50);
    unknown_is_obstacle_ = declare_parameter<bool>("unknown_is_obstacle", true);

    // Husky rectangular footprint in base_footprint coordinates.
    robot_model_shape2d_xs_ = declare_parameter<std::vector<double>>(
      "robot_model_shape2d_xs",
      std::vector<double>{0.550, 0.550, -0.660, -0.660});
    robot_model_shape2d_ys_ = declare_parameter<std::vector<double>>(
      "robot_model_shape2d_ys",
      std::vector<double>{-0.405, 0.405, 0.405, -0.405});

    // Search collision model:
    //   circle    -> original orientation-independent circumscribed-radius inflation.
    //   rectangle -> direction-aware rectangular footprint masks for the 8 A* edge
    //                headings. This is a SEARCH filter only; the final arbitrary-yaw
    //                swept-rectangle admission below remains authoritative.
    search_collision_model_ = declare_parameter<std::string>(
      "search_collision_model", "circle");

    // Optional explicit circle radius. -1.0 keeps the original conservative
    // automatic radius:
    //   circumscribed footprint radius + search_inflation_margin.
    // A smaller explicit radius (for example 0.48 m on this Husky) is allowed
    // only as candidate generation; final swept-rectangle admission must remain on.
    search_circle_radius_ = declare_parameter<double>(
      "search_circle_radius", -1.0);

    // Extra clearance used only when search_circle_radius=-1.0.
    search_inflation_margin_ = declare_parameter<double>(
      "search_inflation_margin", 0.05);

    // Extra clearance added to all four sides of the rectangle search model.
    search_rectangle_padding_ = declare_parameter<double>(
      "search_rectangle_padding", 0.05);

    // Optional post-LOS corner smoothing. Chaikin is deliberately used instead
    // of an unconstrained spline: it preserves endpoints and cannot overshoot the
    // convex hull of each source segment. The smoothed candidate is still passed
    // through the exact swept-footprint admission check; if it fails and fallback
    // is enabled, the unsmoothed LOS polyline is retried.
    path_smoothing_enabled_ = declare_parameter<bool>(
      "path_smoothing_enabled", false);
    path_smoothing_method_ = declare_parameter<std::string>(
      "path_smoothing_method", "chaikin");
    path_smoothing_iterations_ = declare_parameter<int>(
      "path_smoothing_iterations", 1);
    path_smoothing_weight_ = declare_parameter<double>(
      "path_smoothing_weight", 0.25);
    path_smoothing_fallback_to_unsmoothed_ = declare_parameter<bool>(
      "path_smoothing_fallback_to_unsmoothed", true);

    // Final path admission uses the actual rectangular footprint and a
    // translation/yaw sweep on the raw OccupancyGrid.
    final_footprint_validation_enabled_ = declare_parameter<bool>(
      "final_footprint_validation_enabled", true);
    collision_check_max_translation_step_ = declare_parameter<double>(
      "collision_check_max_translation_step", 0.025);
    collision_check_max_rotation_step_ = declare_parameter<double>(
      "collision_check_max_rotation_step", 0.05);

    // When append_exact_goal=true the exact G is metadata for the current
    // GlobalPlanManager. Keep the genuine A* endpoint close to G.
    max_exact_goal_append_distance_ = declare_parameter<double>(
      "max_exact_goal_append_distance", 0.075);

    allow_diagonal_ = declare_parameter<bool>("allow_diagonal", true);
    prevent_diagonal_corner_cutting_ = declare_parameter<bool>(
      "prevent_diagonal_corner_cutting", true);

    enable_line_of_sight_simplification_ = declare_parameter<bool>(
      "enable_line_of_sight_simplification", true);
    output_path_spacing_ = declare_parameter<double>("output_path_spacing", 0.05);

    // End-to-end request budget. This covers inflation-cache construction,
    // A*, LOS simplification, resampling, fresh-TF recheck, and final footprint sweep.
    max_planning_time_sec_ = declare_parameter<double>("max_planning_time_sec", 1.0);
    max_expansions_ = declare_parameter<int>("max_expansions", 500000);

    // A standalone safety/admission check in case the robot moves while planning.
    // The existing GlobalPlanManager performs an additional response-time path
    // attachment check, so this is intentionally small and simple.
    final_start_pose_recheck_enabled_ = declare_parameter<bool>(
      "final_start_pose_recheck_enabled", true);
    final_start_pose_max_translation_change_ = declare_parameter<double>(
      "final_start_pose_max_translation_change", 0.25);
    final_start_pose_max_yaw_change_ = declare_parameter<double>(
      "final_start_pose_max_yaw_change", 0.35);

    // Compatibility with the existing GlobalPlanManager logic:
    // append the exact requested goal after the genuine A* endpoint.
    append_exact_goal_ = declare_parameter<bool>("append_exact_goal", true);

    validate_parameters();
    derive_footprint_geometry();

    if (search_collision_model_ == "circle" &&
        search_circle_radius_ > 0.0 &&
        search_circle_radius_ < footprint_circumscribed_radius_ &&
        !final_footprint_validation_enabled_)
    {
      throw std::invalid_argument(
        "An explicit search_circle_radius smaller than the footprint "
        "circumscribed radius requires final_footprint_validation_enabled=true");
    }

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    const std::string selected_topic =
      grid_source_ == "combined" ?
      octomap_grid_topic_ + " + " + saved_grid_topic_ :
      selected_grid_topic();

    if (grid_source_ == "combined") {
      // Combined mode keeps the dynamic and saved grids as independent ROS
      // subscriptions, then fuses immutable snapshots at planning time. This
      // avoids letting a late callback mutate the map used by an in-flight plan.
      rclcpp::QoS dynamic_grid_qos(rclcpp::KeepLast(1));
      dynamic_grid_qos.reliable();
      dynamic_grid_qos.durability_volatile();

      combined_octomap_grid_sub_ =
        create_subscription<nav_msgs::msg::OccupancyGrid>(
          octomap_grid_topic_,
          dynamic_grid_qos,
          std::bind(
            &SimpleAStarPlannerNode::combined_octomap_grid_callback,
            this,
            std::placeholders::_1));

      rclcpp::QoS saved_grid_qos(rclcpp::KeepLast(1));
      saved_grid_qos.reliable();
      saved_grid_qos.transient_local();

      combined_saved_grid_sub_ =
        create_subscription<nav_msgs::msg::OccupancyGrid>(
          saved_grid_topic_,
          saved_grid_qos,
          std::bind(
            &SimpleAStarPlannerNode::combined_saved_grid_callback,
            this,
            std::placeholders::_1));
    } else {
      rclcpp::QoS grid_qos(rclcpp::KeepLast(1));
      grid_qos.reliable();

      if (grid_source_ == "saved") {
        grid_qos.transient_local();
      } else {
        grid_qos.durability_volatile();
      }

      grid_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        selected_topic,
        grid_qos,
        std::bind(&SimpleAStarPlannerNode::grid_callback, this, std::placeholders::_1));
    }

    plan_service_ = create_service<mrpt_nav_interfaces::srv::MakePlanTo>(
      planner_service_,
      std::bind(
        &SimpleAStarPlannerNode::handle_make_plan,
        this,
        std::placeholders::_1,
        std::placeholders::_2));

    RCLCPP_INFO(
      get_logger(),
      "Simple A* planner ready: source=%s topic='%s' service='%s' "
      "search_model=%s circle_inflation=%.3f m rectangle_padding=%.3f m "
      "footprint=[x %.3f..%.3f, y +/-%.3f] "
      "final_sweep=%s (dxy<=%.3f m, dyaw<=%.3f rad) "
      "LOS=%s smoothing=%s/%s(iter=%d,w=%.2f) spacing=%.3f m "
      "append_exact_goal=%s",
      grid_source_.c_str(),
      selected_topic.c_str(),
      planner_service_.c_str(),
      search_collision_model_.c_str(),
      search_inflation_radius_,
      search_rectangle_padding_,
      -footprint_rear_, footprint_front_, footprint_half_width_,
      final_footprint_validation_enabled_ ? "true" : "false",
      collision_check_max_translation_step_,
      collision_check_max_rotation_step_,
      enable_line_of_sight_simplification_ ? "true" : "false",
      path_smoothing_enabled_ ? "true" : "false",
      path_smoothing_method_.c_str(),
      path_smoothing_iterations_,
      path_smoothing_weight_,
      output_path_spacing_,
      append_exact_goal_ ? "true" : "false");
  }

private:
  void validate_parameters() const
  {
    if (global_frame_.empty() || robot_frame_.empty()) {
      throw std::invalid_argument("global_frame and robot_frame must not be empty");
    }

    if (grid_source_ != "octomap" && grid_source_ != "mola" &&
        grid_source_ != "saved" && grid_source_ != "combined")
    {
      throw std::invalid_argument(
        "grid_source must be one of: octomap, mola, saved, combined");
    }

    if (grid_source_ == "combined") {
      if (octomap_grid_topic_.empty() || saved_grid_topic_.empty()) {
        throw std::invalid_argument(
          "grid_source=combined requires non-empty octomap_grid_topic and "
          "saved_grid_topic");
      }
      if (octomap_grid_topic_ == saved_grid_topic_) {
        throw std::invalid_argument(
          "grid_source=combined requires different octomap_grid_topic and "
          "saved_grid_topic values");
      }
    } else if (selected_grid_topic().empty()) {
      throw std::invalid_argument("selected OccupancyGrid topic must not be empty");
    }

    if (planner_service_.empty()) {
      throw std::invalid_argument("planner_service must not be empty");
    }

    if (!std::isfinite(grid_max_age_sec_) || grid_max_age_sec_ <= 0.0) {
      throw std::invalid_argument("grid_max_age_sec must be > 0");
    }

    if (!std::isfinite(robot_tf_max_age_sec_) || robot_tf_max_age_sec_ <= 0.0) {
      throw std::invalid_argument("robot_tf_max_age_sec must be > 0");
    }

    if (occupancy_threshold_ < 1 || occupancy_threshold_ > 100) {
      throw std::invalid_argument("occupancy_threshold must be in [1, 100]");
    }

    if (robot_model_shape2d_xs_.size() != 4U ||
        robot_model_shape2d_ys_.size() != 4U)
    {
      throw std::invalid_argument(
        "robot_model_shape2d_xs/ys must each contain exactly four rectangle vertices");
    }

    for (std::size_t i = 0; i < robot_model_shape2d_xs_.size(); ++i) {
      if (!std::isfinite(robot_model_shape2d_xs_[i]) ||
          !std::isfinite(robot_model_shape2d_ys_[i]))
      {
        throw std::invalid_argument(
          "robot_model_shape2d_xs/ys must contain only finite values");
      }
    }

    const auto [min_x_it, max_x_it] =
      std::minmax_element(
        robot_model_shape2d_xs_.begin(),
        robot_model_shape2d_xs_.end());
    const auto [min_y_it, max_y_it] =
      std::minmax_element(
        robot_model_shape2d_ys_.begin(),
        robot_model_shape2d_ys_.end());

    if (*min_x_it >= 0.0 || *max_x_it <= 0.0 ||
        *min_y_it >= 0.0 || *max_y_it <= 0.0)
    {
      throw std::invalid_argument(
        "robot rectangle must extend across +/-x and +/-y around base_footprint");
    }

    // The current footprint checker is intentionally a rectangle checker, not a
    // generic polygon checker. Require exactly the four axis-aligned rectangle
    // corners (order may be arbitrary) instead of silently converting an
    // arbitrary four-point polygon into its bounding box.
    constexpr double rectangle_tolerance = 1.0e-9;
    std::array<bool, 4> rectangle_corners_seen{false, false, false, false};

    for (std::size_t i = 0; i < robot_model_shape2d_xs_.size(); ++i) {
      const double x = robot_model_shape2d_xs_[i];
      const double y = robot_model_shape2d_ys_[i];

      const bool x_is_min = std::abs(x - *min_x_it) <= rectangle_tolerance;
      const bool x_is_max = std::abs(x - *max_x_it) <= rectangle_tolerance;
      const bool y_is_min = std::abs(y - *min_y_it) <= rectangle_tolerance;
      const bool y_is_max = std::abs(y - *max_y_it) <= rectangle_tolerance;

      if ((!x_is_min && !x_is_max) || (!y_is_min && !y_is_max)) {
        throw std::invalid_argument(
          "robot_model_shape2d_xs/ys must describe an axis-aligned rectangle");
      }

      const std::size_t corner_id =
        (x_is_max ? 2U : 0U) + (y_is_max ? 1U : 0U);

      if (rectangle_corners_seen[corner_id]) {
        throw std::invalid_argument(
          "robot_model_shape2d_xs/ys contains a duplicate rectangle corner");
      }

      rectangle_corners_seen[corner_id] = true;
    }

    if (!std::all_of(
          rectangle_corners_seen.begin(),
          rectangle_corners_seen.end(),
          [](bool seen) {return seen;}))
    {
      throw std::invalid_argument(
        "robot_model_shape2d_xs/ys must contain all four rectangle corners");
    }

    // footprint_check_on_grid() currently uses a symmetric +/- half-width in Y.
    if (std::abs(*max_y_it + *min_y_it) > rectangle_tolerance) {
      throw std::invalid_argument(
        "robot rectangle must be symmetric about base_footprint y=0");
    }

    if (search_collision_model_ != "circle" &&
        search_collision_model_ != "rectangle")
    {
      throw std::invalid_argument(
        "search_collision_model must be one of: circle, rectangle");
    }

    if (!std::isfinite(search_circle_radius_) ||
        (search_circle_radius_ != -1.0 && search_circle_radius_ <= 0.0))
    {
      throw std::invalid_argument(
        "search_circle_radius must be -1.0 (automatic) or > 0");
    }

    if (!std::isfinite(search_inflation_margin_) ||
        search_inflation_margin_ < 0.0)
    {
      throw std::invalid_argument("search_inflation_margin must be >= 0");
    }

    if (!std::isfinite(search_rectangle_padding_) ||
        search_rectangle_padding_ < 0.0)
    {
      throw std::invalid_argument("search_rectangle_padding must be >= 0");
    }

    if (search_collision_model_ == "rectangle" &&
        !final_footprint_validation_enabled_)
    {
      throw std::invalid_argument(
        "search_collision_model=rectangle requires "
        "final_footprint_validation_enabled=true because the 8-heading "
        "rectangle model is only a search approximation");
    }

    if (path_smoothing_enabled_) {
      if (!final_footprint_validation_enabled_) {
        throw std::invalid_argument(
          "path_smoothing_enabled=true requires "
          "final_footprint_validation_enabled=true");
      }
      if (path_smoothing_method_ != "chaikin") {
        throw std::invalid_argument(
          "path_smoothing_method must currently be 'chaikin'");
      }
      if (path_smoothing_iterations_ < 1 || path_smoothing_iterations_ > 4) {
        throw std::invalid_argument(
          "path_smoothing_iterations must be in [1, 4]");
      }
      if (!std::isfinite(path_smoothing_weight_) ||
          path_smoothing_weight_ <= 0.0 ||
          path_smoothing_weight_ >= 0.5)
      {
        throw std::invalid_argument(
          "path_smoothing_weight must be in (0, 0.5)");
      }
    }

    if (!std::isfinite(collision_check_max_translation_step_) ||
        collision_check_max_translation_step_ <= 0.0)
    {
      throw std::invalid_argument(
        "collision_check_max_translation_step must be > 0");
    }

    if (!std::isfinite(collision_check_max_rotation_step_) ||
        collision_check_max_rotation_step_ <= 0.0)
    {
      throw std::invalid_argument(
        "collision_check_max_rotation_step must be > 0");
    }

    if (!std::isfinite(max_exact_goal_append_distance_) ||
        max_exact_goal_append_distance_ <= 0.0)
    {
      throw std::invalid_argument(
        "max_exact_goal_append_distance must be > 0");
    }

    if (!std::isfinite(output_path_spacing_) || output_path_spacing_ <= 0.0) {
      throw std::invalid_argument("output_path_spacing must be > 0");
    }

    if (!std::isfinite(max_planning_time_sec_) || max_planning_time_sec_ <= 0.0) {
      throw std::invalid_argument("max_planning_time_sec must be > 0");
    }

    if (max_expansions_ <= 0) {
      throw std::invalid_argument("max_expansions must be > 0");
    }

    if (!std::isfinite(final_start_pose_max_translation_change_) ||
        final_start_pose_max_translation_change_ <= 0.0)
    {
      throw std::invalid_argument(
        "final_start_pose_max_translation_change must be > 0");
    }

    if (!std::isfinite(final_start_pose_max_yaw_change_) ||
        final_start_pose_max_yaw_change_ <= 0.0 ||
        final_start_pose_max_yaw_change_ > kPi)
    {
      throw std::invalid_argument(
        "final_start_pose_max_yaw_change must be in (0, pi]");
    }
  }

  void derive_footprint_geometry()
  {
    const auto [min_x_it, max_x_it] =
      std::minmax_element(
        robot_model_shape2d_xs_.begin(),
        robot_model_shape2d_xs_.end());

    footprint_front_ = *max_x_it;
    footprint_rear_ = -*min_x_it;

    footprint_half_width_ = 0.0;
    footprint_circumscribed_radius_ = 0.0;

    for (std::size_t i = 0; i < robot_model_shape2d_xs_.size(); ++i) {
      footprint_half_width_ =
        std::max(footprint_half_width_, std::abs(robot_model_shape2d_ys_[i]));

      footprint_circumscribed_radius_ =
        std::max(
          footprint_circumscribed_radius_,
          std::hypot(
            robot_model_shape2d_xs_[i],
            robot_model_shape2d_ys_[i]));
    }

    search_inflation_radius_ =
      search_circle_radius_ > 0.0 ?
      search_circle_radius_ :
      footprint_circumscribed_radius_ + search_inflation_margin_;
  }

  std::string selected_grid_topic() const
  {
    if (grid_source_ == "octomap" || grid_source_ == "combined") {
      return octomap_grid_topic_;
    }
    if (grid_source_ == "mola") {
      return mola_grid_topic_;
    }
    return saved_grid_topic_;
  }

  bool validate_grid_message(
    const nav_msgs::msg::OccupancyGrid::SharedPtr & msg,
    const char * source_name)
  {
    if (!msg) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Ignoring null %s OccupancyGrid message.", source_name);
      return false;
    }

    if (msg->header.frame_id != global_frame_) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Ignoring %s OccupancyGrid in frame '%s'; expected '%s'.",
        source_name,
        msg->header.frame_id.c_str(),
        global_frame_.c_str());
      return false;
    }

    const std::size_t width = static_cast<std::size_t>(msg->info.width);
    const std::size_t height = static_cast<std::size_t>(msg->info.height);

    if (width == 0 || height == 0 ||
        (height != 0 && width > std::numeric_limits<std::size_t>::max() / height) ||
        msg->data.size() != width * height)
    {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Ignoring malformed %s OccupancyGrid.", source_name);
      return false;
    }

    const auto origin_yaw = quaternion_to_planar_yaw(msg->info.origin.orientation);
    if (!origin_yaw.has_value() ||
        !std::isfinite(msg->info.resolution) ||
        msg->info.resolution <= 0.0 ||
        !std::isfinite(msg->info.origin.position.x) ||
        !std::isfinite(msg->info.origin.position.y))
    {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Ignoring %s OccupancyGrid with invalid resolution/origin.", source_name);
      return false;
    }

    return true;
  }

  void grid_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    if (!validate_grid_message(msg, "selected")) {
      return;
    }

    const rclcpp::Time receive_time = now();
    const rclcpp::Time source_stamp(msg->header.stamp, get_clock()->get_clock_type());

    {
      std::lock_guard<std::mutex> lock(grid_mutex_);
      latest_grid_ = msg;
      latest_grid_stamp_ =
        source_stamp.nanoseconds() == 0 ? receive_time : source_stamp;
      ++grid_revision_;
      if (grid_revision_ == 0) {
        grid_revision_ = 1;
      }
    }
  }

  void combined_octomap_grid_callback(
    const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    if (!validate_grid_message(msg, "OctoMap")) {
      return;
    }

    const rclcpp::Time receive_time = now();
    const rclcpp::Time source_stamp(msg->header.stamp, get_clock()->get_clock_type());

    {
      std::lock_guard<std::mutex> lock(grid_mutex_);
      latest_combined_octomap_grid_ = msg;
      latest_combined_octomap_grid_stamp_ =
        source_stamp.nanoseconds() == 0 ? receive_time : source_stamp;
      ++combined_grid_revision_;
      if (combined_grid_revision_ == 0) {
        combined_grid_revision_ = 1;
      }
    }
  }

  void combined_saved_grid_callback(
    const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    if (!validate_grid_message(msg, "saved")) {
      return;
    }

    const rclcpp::Time receive_time = now();
    const rclcpp::Time source_stamp(msg->header.stamp, get_clock()->get_clock_type());

    {
      std::lock_guard<std::mutex> lock(grid_mutex_);
      latest_combined_saved_grid_ = msg;
      latest_combined_saved_grid_stamp_ =
        source_stamp.nanoseconds() == 0 ? receive_time : source_stamp;
      ++combined_grid_revision_;
      if (combined_grid_revision_ == 0) {
        combined_grid_revision_ = 1;
      }
    }
  }

  std::optional<GridGeometry> grid_geometry(
    const nav_msgs::msg::OccupancyGrid & grid) const
  {
    const auto yaw = quaternion_to_planar_yaw(grid.info.origin.orientation);
    if (!yaw.has_value()) {
      return std::nullopt;
    }

    if (!std::isfinite(grid.info.resolution) || grid.info.resolution <= 0.0 ||
        grid.info.width == 0 || grid.info.height == 0)
    {
      return std::nullopt;
    }

    GridGeometry geom;
    geom.resolution = static_cast<double>(grid.info.resolution);
    geom.origin_x = grid.info.origin.position.x;
    geom.origin_y = grid.info.origin.position.y;
    geom.origin_yaw = yaw.value();
    geom.cos_origin = std::cos(geom.origin_yaw);
    geom.sin_origin = std::sin(geom.origin_yaw);
    geom.width = static_cast<int>(grid.info.width);
    geom.height = static_cast<int>(grid.info.height);
    return geom;
  }

  std::optional<GridCell> world_to_grid(
    const GridGeometry & geom,
    double wx,
    double wy) const
  {
    if (!std::isfinite(wx) || !std::isfinite(wy)) {
      return std::nullopt;
    }

    const double dx = wx - geom.origin_x;
    const double dy = wy - geom.origin_y;

    const double gx_m = geom.cos_origin * dx + geom.sin_origin * dy;
    const double gy_m = -geom.sin_origin * dx + geom.cos_origin * dy;

    const int gx = static_cast<int>(std::floor(gx_m / geom.resolution));
    const int gy = static_cast<int>(std::floor(gy_m / geom.resolution));

    if (gx < 0 || gy < 0 || gx >= geom.width || gy >= geom.height) {
      return std::nullopt;
    }

    return GridCell{gx, gy};
  }

  WorldPoint grid_center_to_world(
    const GridGeometry & geom,
    const GridCell & cell) const
  {
    const double gx_m = (static_cast<double>(cell.x) + 0.5) * geom.resolution;
    const double gy_m = (static_cast<double>(cell.y) + 0.5) * geom.resolution;

    return WorldPoint{
      geom.origin_x + geom.cos_origin * gx_m - geom.sin_origin * gy_m,
      geom.origin_y + geom.sin_origin * gx_m + geom.cos_origin * gy_m
    };
  }

  std::int8_t merge_occupancy_values(
    std::int8_t primary_value,
    std::int8_t secondary_value) const
  {
    const int primary = static_cast<int>(primary_value);
    const int secondary = static_cast<int>(secondary_value);

    // Explicit obstacles from either source always win. Unknown from one source
    // never erases known information from the other source. Only a cell that is
    // unknown in both maps stays unknown, after which unknown_is_obstacle applies
    // exactly as it does for a single source.
    if (primary >= occupancy_threshold_ || secondary >= occupancy_threshold_) {
      return static_cast<std::int8_t>(std::max(primary, secondary));
    }
    if (primary < 0 && secondary < 0) {
      return static_cast<std::int8_t>(-1);
    }
    if (primary < 0) {
      return secondary_value;
    }
    if (secondary < 0) {
      return primary_value;
    }
    return static_cast<std::int8_t>(std::max(primary, secondary));
  }

  std::shared_ptr<nav_msgs::msg::OccupancyGrid> build_combined_grid(
    const nav_msgs::msg::OccupancyGrid & dynamic_grid,
    const nav_msgs::msg::OccupancyGrid & saved_grid,
    const PlanningDeadline & deadline) const
  {
    const auto dynamic_geom = grid_geometry(dynamic_grid);
    const auto saved_geom = grid_geometry(saved_grid);
    if (!dynamic_geom.has_value() || !saved_geom.has_value()) {
      return nullptr;
    }

    // Keep the dynamic OctoMap grid geometry authoritative. This preserves the
    // same planning lattice / world-to-grid contract used by the live planner
    // grid while allowing the saved map to contribute static occupancy.
    auto combined =
      std::make_shared<nav_msgs::msg::OccupancyGrid>(dynamic_grid);

    for (int y = 0; y < dynamic_geom->height; ++y) {
      if ((y & 0x3FU) == 0U && deadline_exceeded(deadline)) {
        return nullptr;
      }

      for (int x = 0; x < dynamic_geom->width; ++x) {
        const GridCell target_cell{x, y};
        const WorldPoint world =
          grid_center_to_world(dynamic_geom.value(), target_cell);
        const auto saved_cell =
          world_to_grid(saved_geom.value(), world.x, world.y);

        if (!saved_cell.has_value()) {
          continue;
        }

        const std::size_t target_idx =
          index_of(dynamic_geom.value(), x, y);
        const std::size_t saved_idx =
          index_of(saved_geom.value(), saved_cell->x, saved_cell->y);

        combined->data[target_idx] =
          merge_occupancy_values(
            combined->data[target_idx],
            saved_grid.data[saved_idx]);
      }
    }

    // A second pass guarantees that every explicitly occupied saved-map cell
    // contributes at least one occupied cell to the dynamic-grid geometry even
    // when the two grids have slightly different origins or resolutions.
    for (int y = 0; y < saved_geom->height; ++y) {
      if ((y & 0x3FU) == 0U && deadline_exceeded(deadline)) {
        return nullptr;
      }

      for (int x = 0; x < saved_geom->width; ++x) {
        const std::size_t saved_idx = index_of(saved_geom.value(), x, y);
        const int value = static_cast<int>(saved_grid.data[saved_idx]);
        if (value < occupancy_threshold_) {
          continue;
        }

        const WorldPoint world =
          grid_center_to_world(saved_geom.value(), GridCell{x, y});
        const auto target_cell =
          world_to_grid(dynamic_geom.value(), world.x, world.y);
        if (!target_cell.has_value()) {
          continue;
        }

        const std::size_t target_idx =
          index_of(dynamic_geom.value(), target_cell->x, target_cell->y);
        combined->data[target_idx] =
          static_cast<std::int8_t>(
            std::max(
              static_cast<int>(combined->data[target_idx]),
              value));
      }
    }

    return combined;
  }

  std::size_t index_of(const GridGeometry & geom, int x, int y) const
  {
    return static_cast<std::size_t>(y) *
      static_cast<std::size_t>(geom.width) +
      static_cast<std::size_t>(x);
  }

  bool in_bounds(const GridGeometry & geom, int x, int y) const
  {
    return x >= 0 && y >= 0 && x < geom.width && y < geom.height;
  }

  std::optional<std::vector<std::uint8_t>> make_raw_blocked_grid(
    const nav_msgs::msg::OccupancyGrid & grid,
    const GridGeometry & geom,
    const PlanningDeadline & deadline) const
  {
    const std::size_t cell_count =
      static_cast<std::size_t>(geom.width) *
      static_cast<std::size_t>(geom.height);

    if (grid.data.size() != cell_count) {
      return std::nullopt;
    }

    std::vector<std::uint8_t> blocked(cell_count, 0U);

    for (std::size_t i = 0; i < cell_count; ++i) {
      if ((i & 0x3FFFU) == 0U && deadline_exceeded(deadline)) {
        return std::nullopt;
      }

      const int value = static_cast<int>(grid.data[i]);
      if (value >= occupancy_threshold_ ||
          (value < 0 && unknown_is_obstacle_))
      {
        blocked[i] = 1U;
      }
    }

    return blocked;
  }

  std::shared_ptr<const std::vector<std::uint8_t>> get_cached_raw_blocked_grid(
    const nav_msgs::msg::OccupancyGrid & grid,
    const GridGeometry & geom,
    std::uint64_t grid_revision,
    const PlanningDeadline & deadline)
  {
    {
      std::lock_guard<std::mutex> lock(raw_blocked_cache_mutex_);
      if (raw_blocked_cache_revision_.has_value() &&
          raw_blocked_cache_revision_.value() == grid_revision &&
          raw_blocked_cache_)
      {
        return raw_blocked_cache_;
      }
    }

    auto built_values = make_raw_blocked_grid(grid, geom, deadline);
    if (!built_values.has_value()) {
      return nullptr;
    }

    auto built =
      std::make_shared<const std::vector<std::uint8_t>>(
        std::move(built_values.value()));

    {
      std::lock_guard<std::mutex> lock(raw_blocked_cache_mutex_);
      raw_blocked_cache_revision_ = grid_revision;
      raw_blocked_cache_ = built;
    }

    return built;
  }

  std::optional<std::vector<std::uint8_t>> make_inflated_blocked_grid(
    const nav_msgs::msg::OccupancyGrid & grid,
    const GridGeometry & geom,
    const PlanningDeadline & deadline) const
  {
    const std::size_t cell_count =
      static_cast<std::size_t>(geom.width) *
      static_cast<std::size_t>(geom.height);

    if (grid.data.size() != cell_count) {
      return std::nullopt;
    }

    std::vector<std::uint8_t> occupied(cell_count, 0U);
    std::vector<std::uint8_t> blocked(cell_count, 0U);

    for (std::size_t i = 0; i < cell_count; ++i) {
      if ((i & 0x3FFFU) == 0U && deadline_exceeded(deadline)) {
        return std::nullopt;
      }

      const int value = static_cast<int>(grid.data[i]);
      const bool is_blocked =
        value >= occupancy_threshold_ ||
        (value < 0 && unknown_is_obstacle_);

      if (is_blocked) {
        occupied[i] = 1U;
        blocked[i] = 1U;
      }
    }

    if (search_inflation_radius_ <= 0.0) {
      return blocked;
    }

    const int radius_cells =
      static_cast<int>(
        std::ceil(search_inflation_radius_ / geom.resolution));

    std::vector<std::pair<int, int>> disk_offsets;
    disk_offsets.reserve(
      static_cast<std::size_t>(
        (2 * radius_cells + 1) * (2 * radius_cells + 1)));

    const double half_cell_diag = 0.5 * kSqrt2 * geom.resolution;

    for (int dy = -radius_cells; dy <= radius_cells; ++dy) {
      if (deadline_exceeded(deadline)) {
        return std::nullopt;
      }

      for (int dx = -radius_cells; dx <= radius_cells; ++dx) {
        const double distance =
          std::hypot(
            static_cast<double>(dx) * geom.resolution,
            static_cast<double>(dy) * geom.resolution);

        if (distance <= search_inflation_radius_ + half_cell_diag) {
          disk_offsets.emplace_back(dx, dy);
        }
      }
    }

    for (int y = 0; y < geom.height; ++y) {
      if (deadline_exceeded(deadline)) {
        return std::nullopt;
      }

      for (int x = 0; x < geom.width; ++x) {
        const std::size_t idx = index_of(geom, x, y);
        if (occupied[idx] == 0U) {
          continue;
        }

        for (const auto & [dx, dy] : disk_offsets) {
          const int nx = x + dx;
          const int ny = y + dy;

          if (in_bounds(geom, nx, ny)) {
            blocked[index_of(geom, nx, ny)] = 1U;
          }
        }
      }
    }

    return blocked;
  }

  std::shared_ptr<const std::vector<std::uint8_t>> get_cached_inflated_grid(
    const nav_msgs::msg::OccupancyGrid & grid,
    const GridGeometry & geom,
    std::uint64_t grid_revision,
    const PlanningDeadline & deadline)
  {
    {
      std::lock_guard<std::mutex> lock(inflation_cache_mutex_);

      if (inflation_cache_revision_.has_value() &&
          inflation_cache_revision_.value() == grid_revision &&
          inflation_cache_)
      {
        RCLCPP_DEBUG(
          get_logger(),
          "Reusing inflated-grid cache for revision %llu.",
          static_cast<unsigned long long>(grid_revision));
        return inflation_cache_;
      }
    }

    auto built_values =
      make_inflated_blocked_grid(grid, geom, deadline);

    if (!built_values.has_value()) {
      return nullptr;
    }

    auto built =
      std::make_shared<const std::vector<std::uint8_t>>(
        std::move(built_values.value()));

    {
      std::lock_guard<std::mutex> lock(inflation_cache_mutex_);
      inflation_cache_revision_ = grid_revision;
      inflation_cache_ = built;
    }

    RCLCPP_DEBUG(
      get_logger(),
      "Built inflated-grid cache for revision %llu.",
      static_cast<unsigned long long>(grid_revision));

    return built;
  }

  bool line_of_sight_clear_supercover(
    const GridGeometry & geom,
    const std::vector<std::uint8_t> & blocked,
    const GridCell & start,
    const GridCell & goal,
    const PlanningDeadline & deadline) const
  {
    if (!in_bounds(geom, start.x, start.y) ||
        !in_bounds(geom, goal.x, goal.y))
    {
      return false;
    }

    auto is_free = [&](int x, int y) -> bool {
      return
        in_bounds(geom, x, y) &&
        blocked[index_of(geom, x, y)] == 0U;
    };

    if (!is_free(start.x, start.y) || !is_free(goal.x, goal.y)) {
      return false;
    }

    if (start == goal) {
      return true;
    }

    // Amanatides/Woo-style grid traversal from cell center to cell center.
    // At an exact corner crossing, inspect both side cells before entering
    // the diagonal cell; this is the important "supercover" behavior.
    int x = start.x;
    int y = start.y;

    const double x0 = static_cast<double>(start.x) + 0.5;
    const double y0 = static_cast<double>(start.y) + 0.5;
    const double x1 = static_cast<double>(goal.x) + 0.5;
    const double y1 = static_cast<double>(goal.y) + 0.5;

    const double dx = x1 - x0;
    const double dy = y1 - y0;

    const int step_x = (dx > 0.0) ? 1 : ((dx < 0.0) ? -1 : 0);
    const int step_y = (dy > 0.0) ? 1 : ((dy < 0.0) ? -1 : 0);

    const double inf = std::numeric_limits<double>::infinity();

    const double t_delta_x =
      step_x == 0 ? inf : std::abs(1.0 / dx);
    const double t_delta_y =
      step_y == 0 ? inf : std::abs(1.0 / dy);

    double t_max_x = inf;
    double t_max_y = inf;

    if (step_x > 0) {
      t_max_x = (std::floor(x0) + 1.0 - x0) / dx;
    } else if (step_x < 0) {
      t_max_x = (x0 - std::floor(x0)) / (-dx);
    }

    if (step_y > 0) {
      t_max_y = (std::floor(y0) + 1.0 - y0) / dy;
    } else if (step_y < 0) {
      t_max_y = (y0 - std::floor(y0)) / (-dy);
    }

    constexpr double corner_eps = 1.0e-12;

    while (x != goal.x || y != goal.y) {
      if (deadline_exceeded(deadline)) {
        return false;
      }

      if (std::abs(t_max_x - t_max_y) <= corner_eps) {
        // Exact corner crossing. The segment touches both adjacent side cells.
        if (step_x != 0 && !is_free(x + step_x, y)) {
          return false;
        }
        if (step_y != 0 && !is_free(x, y + step_y)) {
          return false;
        }

        x += step_x;
        y += step_y;
        t_max_x += t_delta_x;
        t_max_y += t_delta_y;
      } else if (t_max_x < t_max_y) {
        x += step_x;
        t_max_x += t_delta_x;
      } else {
        y += step_y;
        t_max_y += t_delta_y;
      }

      if (!is_free(x, y)) {
        return false;
      }
    }

    return true;
  }

  static int heading_index_from_step(int dx, int dy)
  {
    if (dx == 1 && dy == 0) {return 0;}   //   0 deg
    if (dx == 1 && dy == 1) {return 1;}   //  45 deg
    if (dx == 0 && dy == 1) {return 2;}   //  90 deg
    if (dx == -1 && dy == 1) {return 3;}  // 135 deg
    if (dx == -1 && dy == 0) {return 4;}  // 180 deg
    if (dx == -1 && dy == -1) {return 5;} // 225 deg
    if (dx == 0 && dy == -1) {return 6;}  // 270 deg
    if (dx == 1 && dy == -1) {return 7;}  // 315 deg
    return -1;
  }

  std::array<std::vector<std::pair<int, int>>, 8>
  make_rectangle_search_masks(
    const GridGeometry & geom,
    const PlanningDeadline & deadline) const
  {
    std::array<std::vector<std::pair<int, int>>, 8> masks;

    const double half_cell_diag = 0.5 * kSqrt2 * geom.resolution;
    const double front =
      footprint_front_ + search_rectangle_padding_ + half_cell_diag;
    const double rear =
      footprint_rear_ + search_rectangle_padding_ + half_cell_diag;
    const double half_width =
      footprint_half_width_ + search_rectangle_padding_ + half_cell_diag;
    const double radius =
      footprint_circumscribed_radius_ +
      search_rectangle_padding_ +
      half_cell_diag;

    const int radius_cells =
      static_cast<int>(std::ceil(radius / geom.resolution));

    const std::array<std::pair<int, int>, 8> headings{{
      {1, 0}, {1, 1}, {0, 1}, {-1, 1},
      {-1, 0}, {-1, -1}, {0, -1}, {1, -1}
    }};

    for (std::size_t h = 0; h < headings.size(); ++h) {
      if (deadline_exceeded(deadline)) {
        return {};
      }

      const double yaw =
        std::atan2(
          static_cast<double>(headings[h].second),
          static_cast<double>(headings[h].first));
      const double c = std::cos(yaw);
      const double sn = std::sin(yaw);

      auto & mask = masks[h];
      mask.reserve(
        static_cast<std::size_t>(
          (2 * radius_cells + 1) * (2 * radius_cells + 1)));

      for (int oy = -radius_cells; oy <= radius_cells; ++oy) {
        for (int ox = -radius_cells; ox <= radius_cells; ++ox) {
          const double cell_dx =
            static_cast<double>(ox) * geom.resolution;
          const double cell_dy =
            static_cast<double>(oy) * geom.resolution;

          const double local_x = c * cell_dx + sn * cell_dy;
          const double local_y = -sn * cell_dx + c * cell_dy;

          if (local_x >= -rear && local_x <= front &&
              std::abs(local_y) <= half_width)
          {
            mask.emplace_back(ox, oy);
          }
        }
      }
    }

    return masks;
  }

  bool rectangle_search_pose_clear(
    const GridGeometry & geom,
    const std::vector<std::uint8_t> & raw_blocked,
    const std::vector<std::pair<int, int>> & mask,
    int center_x,
    int center_y) const
  {
    for (const auto & [ox, oy] : mask) {
      const int gx = center_x + ox;
      const int gy = center_y + oy;

      // Search fails closed at map boundaries.
      if (!in_bounds(geom, gx, gy)) {
        return false;
      }

      if (raw_blocked[index_of(geom, gx, gy)] != 0U) {
        return false;
      }
    }

    return true;
  }

  bool line_of_sight_clear_rectangle(
    const nav_msgs::msg::OccupancyGrid & grid,
    const GridGeometry & geom,
    const GridCell & start,
    const GridCell & goal,
    const PlanningDeadline & deadline) const
  {
    if (!in_bounds(geom, start.x, start.y) ||
        !in_bounds(geom, goal.x, goal.y))
    {
      return false;
    }

    if (start == goal) {
      const WorldPoint p = grid_center_to_world(geom, start);
      return footprint_check_on_grid(
        grid,
        geom,
        p.x,
        p.y,
        geom.origin_yaw,
        deadline,
        search_rectangle_padding_) == FootprintCheckResult::CLEAR;
    }

    const WorldPoint a = grid_center_to_world(geom, start);
    const WorldPoint b = grid_center_to_world(geom, goal);

    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double distance = std::hypot(dx, dy);
    const double yaw = std::atan2(dy, dx);

    if (!std::isfinite(distance) || distance <= 1.0e-12) {
      return false;
    }

    const int samples =
      std::max(
        1,
        static_cast<int>(
          std::ceil(
            distance /
            collision_check_max_translation_step_)));

    for (int i = 0; i <= samples; ++i) {
      if (deadline_exceeded(deadline)) {
        return false;
      }

      const double t =
        static_cast<double>(i) / static_cast<double>(samples);

      const FootprintCheckResult result =
        footprint_check_on_grid(
          grid,
          geom,
          a.x + t * dx,
          a.y + t * dy,
          yaw,
          deadline,
          search_rectangle_padding_);

      if (result != FootprintCheckResult::CLEAR) {
        return false;
      }
    }

    return true;
  }

  std::vector<WorldPoint> smooth_polyline_chaikin(
    const std::vector<WorldPoint> & input,
    const PlanningDeadline & deadline) const
  {
    if (!path_smoothing_enabled_ || input.size() <= 2U) {
      return input;
    }

    std::vector<WorldPoint> current = input;

    for (int iteration = 0;
      iteration < path_smoothing_iterations_;
      ++iteration)
    {
      if (deadline_exceeded(deadline)) {
        return {};
      }

      std::vector<WorldPoint> next;
      next.reserve(current.size() * 2U);
      next.push_back(current.front());

      const double w = path_smoothing_weight_;
      const double one_minus_w = 1.0 - w;

      for (std::size_t i = 0; i + 1U < current.size(); ++i) {
        if (deadline_exceeded(deadline)) {
          return {};
        }

        const WorldPoint & a = current[i];
        const WorldPoint & b = current[i + 1U];

        next.push_back(
          WorldPoint{
            one_minus_w * a.x + w * b.x,
            one_minus_w * a.y + w * b.y});

        next.push_back(
          WorldPoint{
            w * a.x + one_minus_w * b.x,
            w * a.y + one_minus_w * b.y});
      }

      next.push_back(current.back());
      current = std::move(next);
    }

    return current;
  }

  std::vector<GridCell> simplify_line_of_sight(
    const nav_msgs::msg::OccupancyGrid & grid,
    const GridGeometry & geom,
    const std::vector<std::uint8_t> & blocked,
    const std::vector<GridCell> & raw_path,
    const PlanningDeadline & deadline) const
  {
    if (!enable_line_of_sight_simplification_ || raw_path.size() <= 2U) {
      return raw_path;
    }

    std::vector<GridCell> simplified;
    simplified.reserve(raw_path.size());
    simplified.push_back(raw_path.front());

    std::size_t anchor = 0U;

    while (anchor + 1U < raw_path.size()) {
      if (deadline_exceeded(deadline)) {
        return {};
      }

      std::size_t next = raw_path.size() - 1U;

      while (next > anchor + 1U) {
        const bool clear =
          search_collision_model_ == "rectangle" ?
          line_of_sight_clear_rectangle(
            grid, geom, raw_path[anchor], raw_path[next], deadline) :
          line_of_sight_clear_supercover(
            geom, blocked, raw_path[anchor], raw_path[next], deadline);

        if (clear) {
          break;
        }

        if (deadline_exceeded(deadline)) {
          return {};
        }

        --next;
      }

      simplified.push_back(raw_path[next]);
      anchor = next;
    }

    return simplified;
  }

  FootprintCheckResult footprint_check_on_grid(
    const nav_msgs::msg::OccupancyGrid & grid,
    const GridGeometry & geom,
    double robot_x,
    double robot_y,
    double robot_yaw,
    const PlanningDeadline & deadline,
    double extra_padding = 0.0) const
  {
    if (!std::isfinite(robot_x) || !std::isfinite(robot_y) ||
        !std::isfinite(robot_yaw) || !std::isfinite(extra_padding) ||
        extra_padding < 0.0 || geom.resolution <= 0.0)
    {
      return FootprintCheckResult::INVALID_GEOMETRY;
    }

    const std::size_t expected_cells =
      static_cast<std::size_t>(geom.width) *
      static_cast<std::size_t>(geom.height);

    if (grid.data.size() != expected_cells) {
      return FootprintCheckResult::INVALID_GRID;
    }

    // Robot center in OccupancyGrid metric coordinates.
    const double dx_origin = robot_x - geom.origin_x;
    const double dy_origin = robot_y - geom.origin_y;

    const double robot_grid_x =
      geom.cos_origin * dx_origin + geom.sin_origin * dy_origin;
    const double robot_grid_y =
      -geom.sin_origin * dx_origin + geom.cos_origin * dy_origin;

    const double half_cell_diag = 0.5 * kSqrt2 * geom.resolution;
    const double search_radius =
      footprint_circumscribed_radius_ + extra_padding + half_cell_diag;

    const int min_x = static_cast<int>(
      std::floor((robot_grid_x - search_radius) / geom.resolution));
    const int max_x = static_cast<int>(
      std::floor((robot_grid_x + search_radius) / geom.resolution));
    const int min_y = static_cast<int>(
      std::floor((robot_grid_y - search_radius) / geom.resolution));
    const int max_y = static_cast<int>(
      std::floor((robot_grid_y + search_radius) / geom.resolution));

    // Fail closed if any part of the footprint could leave the known grid.
    if (min_x < 0 || min_y < 0 ||
        max_x >= geom.width || max_y >= geom.height)
    {
      return FootprintCheckResult::OUT_OF_BOUNDS;
    }

    const double yaw_in_grid = normalize_angle(robot_yaw - geom.origin_yaw);
    const double c = std::cos(yaw_in_grid);
    const double sn = std::sin(yaw_in_grid);

    // Conservative cell-vs-rectangle test: expand the real footprint by half
    // a grid-cell diagonal, then test occupied cell centers in robot coordinates.
    const double front =
      footprint_front_ + extra_padding + half_cell_diag;
    const double rear =
      footprint_rear_ + extra_padding + half_cell_diag;
    const double half_width =
      footprint_half_width_ + extra_padding + half_cell_diag;

    for (int gy = min_y; gy <= max_y; ++gy) {
      if (deadline_exceeded(deadline)) {
        return FootprintCheckResult::TIMED_OUT;
      }

      const double cell_grid_y =
        (static_cast<double>(gy) + 0.5) * geom.resolution;
      const double cell_dy = cell_grid_y - robot_grid_y;

      for (int gx = min_x; gx <= max_x; ++gx) {
        const double cell_grid_x =
          (static_cast<double>(gx) + 0.5) * geom.resolution;
        const double cell_dx = cell_grid_x - robot_grid_x;

        const double local_x = c * cell_dx + sn * cell_dy;
        const double local_y = -sn * cell_dx + c * cell_dy;

        if (local_x < -rear || local_x > front ||
            std::abs(local_y) > half_width)
        {
          continue;
        }

        const int occupancy =
          static_cast<int>(grid.data[index_of(geom, gx, gy)]);

        if (occupancy < 0) {
          if (unknown_is_obstacle_) {
            return FootprintCheckResult::COLLISION;
          }
          continue;
        }

        if (occupancy >= occupancy_threshold_) {
          return FootprintCheckResult::COLLISION;
        }
      }
    }

    return FootprintCheckResult::CLEAR;
  }

  FootprintCheckResult rotation_sweep_check_on_grid(
    const nav_msgs::msg::OccupancyGrid & grid,
    const GridGeometry & geom,
    double x,
    double y,
    double start_yaw,
    double target_yaw,
    const PlanningDeadline & deadline) const
  {
    if (!std::isfinite(start_yaw) || !std::isfinite(target_yaw)) {
      return FootprintCheckResult::INVALID_GEOMETRY;
    }

    const double yaw_delta = normalize_angle(target_yaw - start_yaw);

    const int angular_samples =
      static_cast<int>(
        std::ceil(
          std::abs(yaw_delta) /
          collision_check_max_rotation_step_));

    // Also bound the travel of the furthest footprint point. This closes the
    // gap where a small angular step can still move a corner several cm.
    const double corner_travel =
      footprint_circumscribed_radius_ * std::abs(yaw_delta);

    const int swept_corner_samples =
      static_cast<int>(
        std::ceil(
          corner_travel /
          collision_check_max_translation_step_));

    const int samples =
      std::max({1, angular_samples, swept_corner_samples});

    for (int i = 0; i <= samples; ++i) {
      const double t =
        static_cast<double>(i) / static_cast<double>(samples);

      if (deadline_exceeded(deadline)) {
        return FootprintCheckResult::TIMED_OUT;
      }

      const FootprintCheckResult result =
        footprint_check_on_grid(
          grid,
          geom,
          x,
          y,
          start_yaw + t * yaw_delta,
          deadline);

      if (result != FootprintCheckResult::CLEAR) {
        return result;
      }
    }

    return FootprintCheckResult::CLEAR;
  }

  FootprintCheckResult swept_path_check_on_grid(
    const nav_msgs::msg::OccupancyGrid & grid,
    const GridGeometry & geom,
    const std::vector<Pose2D> & poses,
    const PlanningDeadline & deadline) const
  {
    if (poses.empty()) {
      return FootprintCheckResult::INVALID_GEOMETRY;
    }

    if (poses.size() == 1U) {
      return footprint_check_on_grid(
        grid, geom, poses.front().x, poses.front().y, poses.front().yaw, deadline);
    }

    for (std::size_t i = 0; i + 1U < poses.size(); ++i) {
      const Pose2D & a = poses[i];
      const Pose2D & b = poses[i + 1U];

      const double dx = b.x - a.x;
      const double dy = b.y - a.y;
      const double distance = std::hypot(dx, dy);
      const double yaw_delta = normalize_angle(b.yaw - a.yaw);

      if (!std::isfinite(distance) || !std::isfinite(yaw_delta)) {
        return FootprintCheckResult::INVALID_GEOMETRY;
      }

      const int linear_samples =
        static_cast<int>(
          std::ceil(
            distance /
            collision_check_max_translation_step_));

      const int angular_samples =
        static_cast<int>(
          std::ceil(
            std::abs(yaw_delta) /
            collision_check_max_rotation_step_));

      // Conservative upper bound on motion of any footprint point during this
      // segment: center translation + outer-corner arc length.
      const double swept_footprint_distance =
        distance +
        footprint_circumscribed_radius_ * std::abs(yaw_delta);

      const int swept_footprint_samples =
        static_cast<int>(
          std::ceil(
            swept_footprint_distance /
            collision_check_max_translation_step_));

      const int samples =
        std::max({
          1,
          linear_samples,
          angular_samples,
          swept_footprint_samples
        });

      for (int sample = 0; sample <= samples; ++sample) {
        if (deadline_exceeded(deadline)) {
          return FootprintCheckResult::TIMED_OUT;
        }

        const double t =
          static_cast<double>(sample) /
          static_cast<double>(samples);

        const FootprintCheckResult result =
          footprint_check_on_grid(
            grid,
            geom,
            a.x + t * dx,
            a.y + t * dy,
            a.yaw + t * yaw_delta,
            deadline);

        if (result != FootprintCheckResult::CLEAR) {
          return result;
        }
      }
    }

    return FootprintCheckResult::CLEAR;
  }

  static const char * footprint_check_result_name(
    FootprintCheckResult result)
  {
    switch (result) {
      case FootprintCheckResult::CLEAR:
        return "CLEAR";
      case FootprintCheckResult::COLLISION:
        return "COLLISION";
      case FootprintCheckResult::OUT_OF_BOUNDS:
        return "OUT_OF_BOUNDS";
      case FootprintCheckResult::INVALID_GRID:
        return "INVALID_GRID";
      case FootprintCheckResult::INVALID_GEOMETRY:
        return "INVALID_GEOMETRY";
      case FootprintCheckResult::TIMED_OUT:
        return "TIMED_OUT";
    }

    return "UNKNOWN";
  }

  double grid_heuristic(const GridCell & a, const GridCell & b) const
  {
    const double dx = static_cast<double>(std::abs(a.x - b.x));
    const double dy = static_cast<double>(std::abs(a.y - b.y));

    if (!allow_diagonal_) {
      return dx + dy;  // Manhattan: exact empty-grid cost for 4-connected motion.
    }

    // Octile: exact empty-grid cost for 8-connected unit/sqrt(2) motion.
    return
      std::max(dx, dy) +
      (kSqrt2 - 1.0) * std::min(dx, dy);
  }

  PlanResult run_astar(
    const nav_msgs::msg::OccupancyGrid & grid,
    const GridGeometry & geom,
    const std::vector<std::uint8_t> & blocked,
    const GridCell & start,
    const GridCell & goal,
    const PlanningDeadline & deadline) const
  {
    const std::size_t cell_count =
      static_cast<std::size_t>(geom.width) *
      static_cast<std::size_t>(geom.height);

    const std::size_t start_idx = index_of(geom, start.x, start.y);
    const std::size_t goal_idx = index_of(geom, goal.x, goal.y);

    if (blocked[start_idx] != 0U) {
      return {false, "START_IN_BLOCKED_OR_INFLATED_CELL", {}};
    }

    if (blocked[goal_idx] != 0U) {
      return {false, "GOAL_IN_BLOCKED_OR_INFLATED_CELL", {}};
    }

    const double inf = std::numeric_limits<double>::infinity();

    std::vector<double> g_cost(cell_count, inf);
    std::vector<std::int64_t> parent(cell_count, -1);
    std::vector<std::uint8_t> closed(cell_count, 0U);

    std::priority_queue<
      QueueEntry,
      std::vector<QueueEntry>,
      QueueGreater> open;

    g_cost[start_idx] = 0.0;
    open.push(QueueEntry{
      start_idx,
      grid_heuristic(start, goal),
      0.0});

    const std::vector<std::pair<int, int>> neighbors =
      allow_diagonal_ ?
      std::vector<std::pair<int, int>>{
        {1, 0}, {-1, 0}, {0, 1}, {0, -1},
        {1, 1}, {1, -1}, {-1, 1}, {-1, -1}} :
      std::vector<std::pair<int, int>>{
        {1, 0}, {-1, 0}, {0, 1}, {0, -1}};

    // Rectangle mode keeps the A* state intentionally 2D (x,y), but evaluates
    // each candidate using the orientation of the edge entering that cell.
    // Because orientation is not part of the state, this is not a full SE(2)
    // lattice planner. It is a less-conservative candidate generator whose
    // output MUST pass the final arbitrary-yaw swept-rectangle admission.
    const auto rectangle_masks =
      search_collision_model_ == "rectangle" ?
      make_rectangle_search_masks(geom, deadline) :
      std::array<std::vector<std::pair<int, int>>, 8>{};

    if (search_collision_model_ == "rectangle" &&
        rectangle_masks[0].empty())
    {
      return {
        false,
        deadline_exceeded(deadline) ?
        "PLANNING_TIMEOUT" :
        "RECTANGLE_SEARCH_MASK_BUILD_FAILED",
        {}
      };
    }

    std::array<std::vector<std::uint8_t>, 8> rectangle_clear_cache;
    if (search_collision_model_ == "rectangle") {
      for (auto & cache : rectangle_clear_cache) {
        // 0=unknown, 1=clear, 2=blocked.
        cache.assign(cell_count, 0U);
      }
    }

    int expansions = 0;
    bool found = false;

    while (!open.empty()) {
      const QueueEntry current_entry = open.top();
      open.pop();

      if (current_entry.index >= cell_count) {
        return {false, "INTERNAL_INDEX_ERROR", {}};
      }

      if (closed[current_entry.index] != 0U) {
        continue;
      }

      if (current_entry.g > g_cost[current_entry.index] + 1.0e-12) {
        continue;
      }

      closed[current_entry.index] = 1U;
      ++expansions;

      if (expansions > max_expansions_) {
        return {false, "MAX_EXPANSIONS_REACHED", {}};
      }

      if (deadline_exceeded(deadline)) {
        return {false, "PLANNING_TIMEOUT", {}};
      }

      if (current_entry.index == goal_idx) {
        found = true;
        break;
      }

      const int cx =
        static_cast<int>(
          current_entry.index % static_cast<std::size_t>(geom.width));
      const int cy =
        static_cast<int>(
          current_entry.index / static_cast<std::size_t>(geom.width));

      for (const auto & [dx, dy] : neighbors) {
        const int nx = cx + dx;
        const int ny = cy + dy;

        if (!in_bounds(geom, nx, ny)) {
          continue;
        }

        const std::size_t nidx = index_of(geom, nx, ny);

        if (blocked[nidx] != 0U || closed[nidx] != 0U) {
          continue;
        }

        if (search_collision_model_ == "rectangle") {
          const int heading_index = heading_index_from_step(dx, dy);
          if (heading_index < 0) {
            return {false, "INTERNAL_HEADING_ERROR", {}};
          }

          std::uint8_t & cached =
            rectangle_clear_cache[
              static_cast<std::size_t>(heading_index)][nidx];

          if (cached == 0U) {
            const bool clear =
              rectangle_search_pose_clear(
                geom,
                blocked,
                rectangle_masks[
                  static_cast<std::size_t>(heading_index)],
                nx,
                ny);
            cached = clear ? 1U : 2U;
          }

          if (cached == 2U) {
            continue;
          }
        }

        const bool diagonal = dx != 0 && dy != 0;

        if (diagonal && prevent_diagonal_corner_cutting_) {
          const int side1_x = cx + dx;
          const int side1_y = cy;
          const int side2_x = cx;
          const int side2_y = cy + dy;

          if (!in_bounds(geom, side1_x, side1_y) ||
              !in_bounds(geom, side2_x, side2_y) ||
              blocked[index_of(geom, side1_x, side1_y)] != 0U ||
              blocked[index_of(geom, side2_x, side2_y)] != 0U)
          {
            continue;
          }
        }

        const double step_cost = diagonal ? kSqrt2 : 1.0;
        const double tentative_g =
          g_cost[current_entry.index] + step_cost;

        if (tentative_g + 1.0e-12 < g_cost[nidx]) {
          g_cost[nidx] = tentative_g;
          parent[nidx] = static_cast<std::int64_t>(current_entry.index);

          const GridCell neighbor_cell{nx, ny};
          const double f =
            tentative_g + grid_heuristic(neighbor_cell, goal);

          open.push(QueueEntry{nidx, f, tentative_g});
        }
      }
    }

    if (!found) {
      return {false, "NO_PATH", {}};
    }

    std::vector<GridCell> raw_cells;
    raw_cells.reserve(static_cast<std::size_t>(expansions));

    std::size_t current = goal_idx;

    while (true) {
      if (deadline_exceeded(deadline)) {
        return {false, "PLANNING_TIMEOUT", {}};
      }

      const int x =
        static_cast<int>(current % static_cast<std::size_t>(geom.width));
      const int y =
        static_cast<int>(current / static_cast<std::size_t>(geom.width));

      raw_cells.push_back(GridCell{x, y});

      if (current == start_idx) {
        break;
      }

      const std::int64_t p = parent[current];
      if (p < 0) {
        return {false, "PARENT_CHAIN_BROKEN", {}};
      }

      current = static_cast<std::size_t>(p);
      if (current >= cell_count) {
        return {false, "PARENT_INDEX_INVALID", {}};
      }
    }

    std::reverse(raw_cells.begin(), raw_cells.end());

    const std::vector<GridCell> simplified_cells =
      simplify_line_of_sight(grid, geom, blocked, raw_cells, deadline);

    if (simplified_cells.empty()) {
      return {
        false,
        deadline_exceeded(deadline) ? "PLANNING_TIMEOUT" : "LOS_SIMPLIFICATION_FAILED",
        {}
      };
    }

    std::vector<WorldPoint> polyline;
    polyline.reserve(simplified_cells.size());

    for (const GridCell & cell : simplified_cells) {
      if (deadline_exceeded(deadline)) {
        return {false, "PLANNING_TIMEOUT", {}};
      }

      polyline.push_back(grid_center_to_world(geom, cell));
    }

    return {true, "OK", std::move(polyline)};
  }

  std::vector<WorldPoint> resample_polyline(
    const std::vector<WorldPoint> & input,
    const PlanningDeadline & deadline) const
  {
    if (input.size() <= 1U) {
      return input;
    }

    std::vector<WorldPoint> output;
    output.push_back(input.front());

    for (std::size_t i = 0; i + 1U < input.size(); ++i) {
      if (deadline_exceeded(deadline)) {
        return {};
      }

      const WorldPoint & a = input[i];
      const WorldPoint & b = input[i + 1U];

      const double dx = b.x - a.x;
      const double dy = b.y - a.y;
      const double length = std::hypot(dx, dy);

      if (!std::isfinite(length)) {
        return {};
      }

      if (length <= 1.0e-12) {
        continue;
      }

      const int segments =
        std::max(
          1,
          static_cast<int>(
            std::ceil(length / output_path_spacing_)));

      for (int k = 1; k <= segments; ++k) {
        const double t =
          static_cast<double>(k) /
          static_cast<double>(segments);

        output.push_back(
          WorldPoint{
            a.x + t * dx,
            a.y + t * dy});
      }
    }

    return output;
  }

  std::vector<Pose2D> build_execution_poses(
    std::vector<WorldPoint> sampled,
    const RobotPose2D & robot,
    const geometry_msgs::msg::Pose & exact_goal,
    double exact_goal_yaw) const
  {
    if (sampled.empty()) {
      return {};
    }

    const WorldPoint original_first = sampled.front();

    // Exact-start adjustment: replace the first cell-center sample with the
    // fresh TF pose. The final swept-footprint admission below rechecks this
    // changed first segment before publication.
    sampled.front() = WorldPoint{robot.x, robot.y};

    // Same-cell A* can collapse to one cell-center point. Preserve that genuine
    // grid endpoint when it is distinct from the exact TF start so the manager
    // can remove its appended exact G without leaving only one executable pose.
    if (sampled.size() == 1U) {
      const double center_gap =
        std::hypot(
          original_first.x - robot.x,
          original_first.y - robot.y);

      if (std::isfinite(center_gap) && center_gap > 1.0e-6) {
        sampled.push_back(original_first);
      } else if (!append_exact_goal_) {
        const double goal_gap =
          std::hypot(
            exact_goal.position.x - robot.x,
            exact_goal.position.y - robot.y);

        if (std::isfinite(goal_gap) && goal_gap > 1.0e-6) {
          sampled.push_back(
            WorldPoint{
              exact_goal.position.x,
              exact_goal.position.y});
        }
      }
    }

    std::vector<Pose2D> poses;
    poses.reserve(sampled.size() + (!append_exact_goal_ ? 1U : 0U));

    // Simple A* plans only XY geometry. Construct each executable pose yaw from
    // the OUTGOING translation segment rather than from the robot's current TF
    // yaw or the incoming segment. This keeps the path orientation consistent
    // with the motion direction expected by downstream path followers.
    for (std::size_t i = 0; i < sampled.size(); ++i) {
      double yaw = robot.yaw;

      if (i + 1U < sampled.size()) {
        const double dx = sampled[i + 1U].x - sampled[i].x;
        const double dy = sampled[i + 1U].y - sampled[i].y;

        if (std::hypot(dx, dy) > 1.0e-9) {
          yaw = std::atan2(dy, dx);
        } else if (!poses.empty()) {
          yaw = poses.back().yaw;
        }
      } else if (!poses.empty()) {
        // The final genuine A* sample has no outgoing A* segment. Preserve the
        // heading of the final translation unless an exact executable goal is
        // appended below, in which case this yaw is updated to point to it.
        yaw = poses.back().yaw;
      }

      poses.push_back(
        Pose2D{
          sampled[i].x,
          sampled[i].y,
          normalize_angle(yaw)});
    }

    if (!append_exact_goal_) {
      const Pose2D exact{
        exact_goal.position.x,
        exact_goal.position.y,
        normalize_angle(exact_goal_yaw)};

      const double terminal_dx = exact.x - poses.back().x;
      const double terminal_dy = exact.y - poses.back().y;
      const double terminal_gap = std::hypot(terminal_dx, terminal_dy);

      if (terminal_gap > 1.0e-9) {
        // The last sampled path pose owns the outgoing segment to the exact goal,
        // so orient it along that displacement. The exact goal itself keeps the
        // requested final yaw for terminal alignment.
        poses.back().yaw =
          normalize_angle(std::atan2(terminal_dy, terminal_dx));
        poses.push_back(exact);
      } else {
        poses.back().yaw = exact.yaw;
      }
    }

    return poses;
  }

  RobotPoseResult current_robot_pose() const
  {
    RobotPoseResult result;

    try {
      const geometry_msgs::msg::TransformStamped tf =
        tf_buffer_->lookupTransform(
          global_frame_,
          robot_frame_,
          tf2::TimePointZero);

      const rclcpp::Time tf_stamp(
        tf.header.stamp,
        get_clock()->get_clock_type());

      const rclcpp::Time now_time = now();

      if (tf_stamp.nanoseconds() == 0 && now_time.nanoseconds() > 0) {
        result.status = RobotPoseStatus::ZERO_TIMESTAMP;
        result.detail =
          "Transform has zero timestamp while ROS time is non-zero.";
        return result;
      }

      const double age = (now_time - tf_stamp).seconds();
      result.tf_age_sec = age;

      if (!std::isfinite(age)) {
        result.status = RobotPoseStatus::INVALID_TIMESTAMP_AGE;
        result.detail = "Computed TF age is non-finite.";
        return result;
      }

      if (age < 0.0) {
        result.status = RobotPoseStatus::TF_FROM_FUTURE;
        result.detail =
          "TF timestamp is newer than the node's current ROS time.";
        return result;
      }

      if (age > robot_tf_max_age_sec_) {
        result.status = RobotPoseStatus::TF_TOO_OLD;
        result.detail =
          "TF age exceeds robot_tf_max_age_sec.";
        return result;
      }

      const double x = tf.transform.translation.x;
      const double y = tf.transform.translation.y;

      if (!std::isfinite(x) || !std::isfinite(y)) {
        result.status = RobotPoseStatus::INVALID_TRANSLATION;
        result.detail =
          "TF translation contains a non-finite x or y value.";
        return result;
      }

      const auto yaw =
        quaternion_to_planar_yaw(tf.transform.rotation);

      if (!yaw.has_value()) {
        result.status = RobotPoseStatus::INVALID_ORIENTATION;
        result.detail =
          "TF quaternion is invalid, non-finite, degenerate, or exceeds "
          "the allowed planar roll/pitch tolerance.";
        return result;
      }

      result.status = RobotPoseStatus::OK;
      result.pose = RobotPose2D{x, y, yaw.value()};
      result.detail = "OK";
      return result;
    }
    catch (const tf2::TransformException & e) {
      result.status = RobotPoseStatus::TF_LOOKUP_FAILED;
      result.detail = e.what();
      return result;
    }
  }

  void handle_make_plan(
    const std::shared_ptr<mrpt_nav_interfaces::srv::MakePlanTo::Request> request,
    std::shared_ptr<mrpt_nav_interfaces::srv::MakePlanTo::Response> response)
  {
    const auto started = SteadyClock::now();
    const auto deadline =
      started +
      std::chrono::duration_cast<SteadyClock::duration>(
        std::chrono::duration<double>(max_planning_time_sec_));

    response->valid_path_found = false;
    response->waypoints.waypoints.clear();
    response->waypoints.header.frame_id = global_frame_;
    response->waypoints.header.stamp = now();

    if (request->target.header.frame_id != global_frame_) {
      RCLCPP_ERROR(
        get_logger(),
        "Rejected goal in frame '%s'; expected '%s'.",
        request->target.header.frame_id.c_str(),
        global_frame_.c_str());
      return;
    }

    if (!std::isfinite(request->target.pose.position.x) ||
        !std::isfinite(request->target.pose.position.y) ||
        !std::isfinite(request->target.pose.position.z))
    {
      RCLCPP_ERROR(get_logger(), "Rejected non-finite goal position x/y/z.");
      return;
    }

    const auto goal_yaw =
      quaternion_to_planar_yaw(request->target.pose.orientation);

    if (!goal_yaw.has_value()) {
      RCLCPP_ERROR(get_logger(), "Rejected non-planar/invalid goal orientation.");
      return;
    }

    nav_msgs::msg::OccupancyGrid::SharedPtr grid;
    std::optional<rclcpp::Time> grid_stamp;
    std::uint64_t grid_revision = 0;

    // These source pointers are retained only for the final commit check in
    // combined mode. The actual planning map below is an immutable fused copy.
    nav_msgs::msg::OccupancyGrid::SharedPtr combined_octomap_snapshot;
    nav_msgs::msg::OccupancyGrid::SharedPtr combined_saved_snapshot;

    if (grid_source_ == "combined") {
      std::optional<rclcpp::Time> octomap_stamp;

      {
        std::lock_guard<std::mutex> lock(grid_mutex_);
        combined_octomap_snapshot = latest_combined_octomap_grid_;
        combined_saved_snapshot = latest_combined_saved_grid_;
        octomap_stamp = latest_combined_octomap_grid_stamp_;
        grid_revision = combined_grid_revision_;
      }

      if (!combined_octomap_snapshot || !combined_saved_snapshot ||
          !octomap_stamp.has_value())
      {
        RCLCPP_WARN(
          get_logger(),
          "Combined grid mode is waiting for both OctoMap '%s' and saved map '%s'.",
          octomap_grid_topic_.c_str(),
          saved_grid_topic_.c_str());
        return;
      }

      const double age = (now() - octomap_stamp.value()).seconds();
      if (!std::isfinite(age) || age < 0.0 || age > grid_max_age_sec_) {
        RCLCPP_WARN(
          get_logger(),
          "Latest OctoMap OccupancyGrid is stale in combined mode: "
          "age=%.3f s, limit=%.3f s.",
          age, grid_max_age_sec_);
        return;
      }

      grid =
        build_combined_grid(
          *combined_octomap_snapshot,
          *combined_saved_snapshot,
          deadline);
      grid_stamp = octomap_stamp;

      if (!grid) {
        if (deadline_exceeded(deadline)) {
          RCLCPP_WARN(
            get_logger(),
            "A* request exceeded the %.3f s end-to-end planning budget while "
            "fusing OctoMap and saved OccupancyGrids.",
            max_planning_time_sec_);
        } else {
          RCLCPP_ERROR(
            get_logger(),
            "Failed to fuse OctoMap and saved OccupancyGrids.");
        }
        return;
      }
    } else {
      {
        std::lock_guard<std::mutex> lock(grid_mutex_);
        grid = latest_grid_;
        grid_stamp = latest_grid_stamp_;
        grid_revision = grid_revision_;
      }

      if (!grid || !grid_stamp.has_value()) {
        RCLCPP_WARN(get_logger(), "No valid OccupancyGrid is available yet.");
        return;
      }

      if (grid_source_ != "saved") {
        const double age = (now() - grid_stamp.value()).seconds();

        if (!std::isfinite(age) || age < 0.0 || age > grid_max_age_sec_) {
          RCLCPP_WARN(
            get_logger(),
            "Latest OccupancyGrid is stale: age=%.3f s, limit=%.3f s.",
            age, grid_max_age_sec_);
          return;
        }
      }
    }

    const auto geom = grid_geometry(*grid);
    if (!geom.has_value()) {
      RCLCPP_ERROR(get_logger(), "OccupancyGrid geometry is invalid.");
      return;
    }

    const RobotPoseResult robot_result = current_robot_pose();
    if (!robot_result.pose.has_value()) {
      RCLCPP_WARN(
        get_logger(),
        "Cannot obtain robot pose %s -> %s: status=%s age=%.3f s "
        "(max_age=%.3f s). %s",
        global_frame_.c_str(),
        robot_frame_.c_str(),
        robot_pose_status_name(robot_result.status),
        robot_result.tf_age_sec,
        robot_tf_max_age_sec_,
        robot_result.detail.c_str());
      return;
    }

    const RobotPose2D robot = robot_result.pose.value();

    RCLCPP_DEBUG(
      get_logger(),
      "Robot TF %s -> %s: x=%.3f y=%.3f yaw=%.3f rad (%.1f deg), age=%.3f s.",
      global_frame_.c_str(),
      robot_frame_.c_str(),
      robot.x,
      robot.y,
      robot.yaw,
      robot.yaw * 180.0 / kPi,
      robot_result.tf_age_sec);

    const auto start_cell =
      world_to_grid(geom.value(), robot.x, robot.y);

    const auto goal_cell =
      world_to_grid(
        geom.value(),
        request->target.pose.position.x,
        request->target.pose.position.y);

    if (!start_cell.has_value()) {
      RCLCPP_ERROR(get_logger(), "Robot start pose lies outside the planning grid.");
      return;
    }

    if (!goal_cell.has_value()) {
      RCLCPP_ERROR(get_logger(), "Requested goal lies outside the planning grid.");
      return;
    }

    const auto search_blocked =
      search_collision_model_ == "rectangle" ?
      get_cached_raw_blocked_grid(
        *grid,
        geom.value(),
        grid_revision,
        deadline) :
      get_cached_inflated_grid(
        *grid,
        geom.value(),
        grid_revision,
        deadline);

    if (!search_blocked || search_blocked->empty()) {
      if (deadline_exceeded(deadline)) {
        RCLCPP_WARN(
          get_logger(),
          "A* request exceeded the %.3f s end-to-end planning budget while "
          "building the %s search collision representation.",
          max_planning_time_sec_,
          search_collision_model_.c_str());
      } else {
        RCLCPP_ERROR(
          get_logger(),
          "Failed to build/retrieve the %s search collision representation.",
          search_collision_model_.c_str());
      }
      return;
    }

    PlanResult plan =
      run_astar(
        *grid,
        geom.value(),
        *search_blocked,
        start_cell.value(),
        goal_cell.value(),
        deadline);

    if (!plan.success) {
      RCLCPP_WARN(
        get_logger(),
        "A* failed on grid revision %llu: %s.",
        static_cast<unsigned long long>(grid_revision),
        plan.reason.c_str());
      return;
    }

    RobotPose2D admitted_robot = robot;

    if (final_start_pose_recheck_enabled_) {
      if (deadline_exceeded(deadline)) {
        RCLCPP_WARN(
          get_logger(),
          "A* request exceeded the %.3f s end-to-end planning budget before final TF admission.",
          max_planning_time_sec_);
        return;
      }

      const RobotPoseResult final_robot_result = current_robot_pose();
      if (!final_robot_result.pose.has_value()) {
        RCLCPP_WARN(
          get_logger(),
          "Rejected A* result during final start-pose admission: "
          "TF %s -> %s status=%s age=%.3f s (max_age=%.3f s). %s",
          global_frame_.c_str(),
          robot_frame_.c_str(),
          robot_pose_status_name(final_robot_result.status),
          final_robot_result.tf_age_sec,
          robot_tf_max_age_sec_,
          final_robot_result.detail.c_str());
        return;
      }

      const RobotPose2D final_robot = final_robot_result.pose.value();

      const double translation_change =
        std::hypot(final_robot.x - robot.x, final_robot.y - robot.y);
      const double yaw_change =
        std::abs(normalize_angle(final_robot.yaw - robot.yaw));

      if (!std::isfinite(translation_change) || !std::isfinite(yaw_change) ||
          translation_change > final_start_pose_max_translation_change_ ||
          yaw_change > final_start_pose_max_yaw_change_)
      {
        RCLCPP_WARN(
          get_logger(),
          "Rejected A* result because robot start state changed too much during planning: "
          "translation=%.3f m (limit %.3f), yaw=%.3f rad (limit %.3f).",
          translation_change,
          final_start_pose_max_translation_change_,
          yaw_change,
          final_start_pose_max_yaw_change_);
        return;
      }

      admitted_robot = final_robot;
    }

    std::vector<WorldPoint> preferred_polyline = plan.points;
    bool preferred_is_smoothed = false;

    if (path_smoothing_enabled_ && plan.points.size() > 2U) {
      preferred_polyline =
        smooth_polyline_chaikin(plan.points, deadline);

      if (preferred_polyline.empty()) {
        if (deadline_exceeded(deadline)) {
          RCLCPP_WARN(
            get_logger(),
            "A* request exceeded the %.3f s end-to-end planning budget during "
            "path smoothing.",
            max_planning_time_sec_);
          return;
        }

        RCLCPP_WARN(
          get_logger(),
          "Path smoothing failed; using the unsmoothed LOS polyline.");
        preferred_polyline = plan.points;
      } else {
        preferred_is_smoothed = true;
      }
    }

    auto build_and_admit =
      [&](const std::vector<WorldPoint> & polyline,
          const char * candidate_name,
          bool log_rejection)
      -> std::optional<std::vector<Pose2D>>
      {
        std::vector<WorldPoint> sampled =
          resample_polyline(polyline, deadline);

        if (sampled.empty()) {
          if (log_rejection) {
            RCLCPP_WARN(
              get_logger(),
              "%s candidate produced an empty/invalid sampled path.",
              candidate_name);
          }
          return std::nullopt;
        }

        std::vector<Pose2D> poses =
          build_execution_poses(
            std::move(sampled),
            admitted_robot,
            request->target.pose,
            goal_yaw.value());

        if (poses.empty()) {
          if (log_rejection) {
            RCLCPP_WARN(
              get_logger(),
              "%s candidate failed to construct executable poses.",
              candidate_name);
          }
          return std::nullopt;
        }
        // In manager-compatibility mode the last executable pose is the genuine
        // A* endpoint P and exact G is appended only after validation.
        if (append_exact_goal_) {
          const Pose2D & terminal = poses.back();
          const double terminal_gap =
            std::hypot(
              request->target.pose.position.x - terminal.x,
              request->target.pose.position.y - terminal.y);

          if (!std::isfinite(terminal_gap) ||
              terminal_gap > max_exact_goal_append_distance_)
          {
            if (log_rejection) {
              RCLCPP_WARN(
                get_logger(),
                "%s candidate terminal endpoint is %.3f m from exact goal; "
                "limit is %.3f m.",
                candidate_name,
                terminal_gap,
                max_exact_goal_append_distance_);
            }
            return std::nullopt;
          }
        }

        if (final_footprint_validation_enabled_) {
          // Simple A* is an XY geometric planner. The first path pose carries the
          // intended first translation heading, not necessarily the robot's current
          // physical yaw. Validate the required in-place alignment explicitly.
          FootprintCheckResult final_check =
            rotation_sweep_check_on_grid(
              *grid,
              geom.value(),
              admitted_robot.x,
              admitted_robot.y,
              admitted_robot.yaw,
              poses.front().yaw,
              deadline);

          if (final_check == FootprintCheckResult::CLEAR) {
            final_check =
              swept_path_check_on_grid(
                *grid,
                geom.value(),
                poses,
                deadline);
          }

          if (final_check == FootprintCheckResult::CLEAR &&
              append_exact_goal_)
          {
            const Pose2D & terminal = poses.back();

            final_check =
              rotation_sweep_check_on_grid(
                *grid,
                geom.value(),
                terminal.x,
                terminal.y,
                terminal.yaw,
                goal_yaw.value(),
                deadline);
          }

          if (final_check != FootprintCheckResult::CLEAR) {
            if (log_rejection) {
              if (final_check == FootprintCheckResult::TIMED_OUT) {
                RCLCPP_WARN(
                  get_logger(),
                  "%s candidate exceeded the %.3f s planning budget during "
                  "final swept-footprint validation.",
                  candidate_name,
                  max_planning_time_sec_);
              } else {
                RCLCPP_WARN(
                  get_logger(),
                  "%s candidate rejected by final rectangular swept-footprint "
                  "validation: %s.",
                  candidate_name,
                  footprint_check_result_name(final_check));
              }
            }

            return std::nullopt;
          }
        }

        return poses;
      };

    std::optional<std::vector<Pose2D>> admitted =
      build_and_admit(
        preferred_polyline,
        preferred_is_smoothed ? "Smoothed" : "Unsmoothed",
        true);

    if (!admitted.has_value() &&
        preferred_is_smoothed &&
        path_smoothing_fallback_to_unsmoothed_ &&
        !deadline_exceeded(deadline))
    {
      RCLCPP_WARN(
        get_logger(),
        "Smoothed path was not admissible; retrying the unsmoothed LOS path.");

      admitted =
        build_and_admit(
          plan.points,
          "Unsmoothed fallback",
          true);
    }

    if (!admitted.has_value()) {
      return;
    }

    std::vector<Pose2D> execution_poses = std::move(admitted.value());

    if (deadline_exceeded(deadline)) {
      RCLCPP_WARN(
        get_logger(),
        "Discarding A* result because the complete request exceeded the %.3f s "
        "end-to-end planning budget.",
        max_planning_time_sec_);
      return;
    }

    // Recheck dynamic-grid freshness at the actual publish decision too.
    if (grid_source_ != "saved") {
      const double final_grid_age = (now() - grid_stamp.value()).seconds();
      if (!std::isfinite(final_grid_age) ||
          final_grid_age < 0.0 ||
          final_grid_age > grid_max_age_sec_)
      {
        RCLCPP_WARN(
          get_logger(),
          "Discarding A* result because its grid snapshot became stale during planning "
          "(age=%.3f s, limit=%.3f s).",
          final_grid_age,
          grid_max_age_sec_);
        return;
      }
    }

    // If a newer source grid arrived while planning/validation was running,
    // do not publish a path proven against an obsolete snapshot.
    {
      std::lock_guard<std::mutex> lock(grid_mutex_);
      if (grid_source_ == "combined") {
        if (latest_combined_octomap_grid_ != combined_octomap_snapshot ||
            latest_combined_saved_grid_ != combined_saved_snapshot ||
            combined_grid_revision_ != grid_revision)
        {
          RCLCPP_WARN(
            get_logger(),
            "Discarding A* result because a newer combined-map source revision "
            "arrived before commit.");
          return;
        }
      } else if (latest_grid_ != grid || grid_revision_ != grid_revision) {
        RCLCPP_WARN(
          get_logger(),
          "Discarding A* result because a newer OccupancyGrid revision arrived before commit.");
        return;
      }
    }

    response->waypoints.waypoints.reserve(
      execution_poses.size() + (append_exact_goal_ ? 1U : 0U));

    for (const Pose2D & pose : execution_poses) {
      mrpt_msgs::msg::Waypoint waypoint;
      waypoint.target.position.x = pose.x;
      waypoint.target.position.y = pose.y;
      waypoint.target.position.z = request->target.pose.position.z;
      waypoint.target.orientation = yaw_to_quaternion(pose.yaw);
      response->waypoints.waypoints.push_back(std::move(waypoint));
    }

    if (append_exact_goal_) {
      mrpt_msgs::msg::Waypoint exact_goal;
      exact_goal.target = request->target.pose;
      response->waypoints.waypoints.push_back(std::move(exact_goal));
    }

    const double elapsed =
      std::chrono::duration<double>(
        SteadyClock::now() - started).count();

    response->valid_path_found = true;

    RCLCPP_INFO(
      get_logger(),
      "A* success: grid_revision=%llu search_model=%s smoothing=%s "
      "path=%zu poses elapsed=%.3f s.",
      static_cast<unsigned long long>(grid_revision),
      search_collision_model_.c_str(),
      path_smoothing_enabled_ ? "enabled" : "disabled",
      response->waypoints.waypoints.size(),
      elapsed);
  }

  // Parameters
  std::string global_frame_;
  std::string robot_frame_;
  std::string grid_source_;
  std::string octomap_grid_topic_;
  std::string mola_grid_topic_;
  std::string saved_grid_topic_;
  std::string planner_service_;

  double grid_max_age_sec_{2.0};
  double robot_tf_max_age_sec_{0.5};

  int occupancy_threshold_{50};
  bool unknown_is_obstacle_{true};

  std::vector<double> robot_model_shape2d_xs_;
  std::vector<double> robot_model_shape2d_ys_;

  std::string search_collision_model_{"circle"};
  double search_circle_radius_{-1.0};
  double search_inflation_margin_{0.05};
  double search_inflation_radius_{0.0};
  double search_rectangle_padding_{0.05};

  bool path_smoothing_enabled_{false};
  std::string path_smoothing_method_{"chaikin"};
  int path_smoothing_iterations_{1};
  double path_smoothing_weight_{0.25};
  bool path_smoothing_fallback_to_unsmoothed_{true};

  double footprint_front_{0.0};
  double footprint_rear_{0.0};
  double footprint_half_width_{0.0};
  double footprint_circumscribed_radius_{0.0};

  bool final_footprint_validation_enabled_{true};
  double collision_check_max_translation_step_{0.025};
  double collision_check_max_rotation_step_{0.05};
  double max_exact_goal_append_distance_{0.075};

  bool allow_diagonal_{true};
  bool prevent_diagonal_corner_cutting_{true};

  bool enable_line_of_sight_simplification_{true};
  double output_path_spacing_{0.05};

  double max_planning_time_sec_{1.0};
  int max_expansions_{500000};

  bool final_start_pose_recheck_enabled_{true};
  double final_start_pose_max_translation_change_{0.25};
  double final_start_pose_max_yaw_change_{0.35};

  bool append_exact_goal_{true};

  // ROS
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr combined_octomap_grid_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr combined_saved_grid_sub_;
  rclcpp::Service<mrpt_nav_interfaces::srv::MakePlanTo>::SharedPtr plan_service_;

  // Grid state
  mutable std::mutex grid_mutex_;
  nav_msgs::msg::OccupancyGrid::SharedPtr latest_grid_;
  std::optional<rclcpp::Time> latest_grid_stamp_;
  std::uint64_t grid_revision_{0};

  // Combined-mode source snapshots. The saved grid is static/transient-local;
  // the OctoMap grid is dynamic/volatile and owns the freshness deadline.
  nav_msgs::msg::OccupancyGrid::SharedPtr latest_combined_octomap_grid_;
  std::optional<rclcpp::Time> latest_combined_octomap_grid_stamp_;
  nav_msgs::msg::OccupancyGrid::SharedPtr latest_combined_saved_grid_;
  std::optional<rclcpp::Time> latest_combined_saved_grid_stamp_;
  std::uint64_t combined_grid_revision_{0};

  // Raw blocked grid cache used by rectangle search.
  mutable std::mutex raw_blocked_cache_mutex_;
  std::optional<std::uint64_t> raw_blocked_cache_revision_;
  std::shared_ptr<const std::vector<std::uint8_t>> raw_blocked_cache_;

  // Lazy circle-inflation cache: rebuilt only once per accepted grid revision.
  mutable std::mutex inflation_cache_mutex_;
  std::optional<std::uint64_t> inflation_cache_revision_;
  std::shared_ptr<const std::vector<std::uint8_t>> inflation_cache_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    rclcpp::spin(std::make_shared<SimpleAStarPlannerNode>());
  } catch (const std::exception & e) {
    std::cerr << "simple_astar_planner_node fatal error: " << e.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
