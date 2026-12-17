#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <iostream>
#include <exception>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int64.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"

#include "mrpt_nav_interfaces/srv/make_plan_to.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"

// Custom messages //
#include "navigation_demo/msg/controller_completion.hpp"
#include "navigation_demo/msg/global_plan.hpp"

#include "navigation_demo/math_constants.hpp"
#include "navigation_demo/math_helpers.hpp"

using namespace std::chrono_literals;

namespace {
    std::optional<std::string> pose_geometry_error(const geometry_msgs::msg::Pose& pose) {
        if (!navigation_demo::math::pose_has_finite_position(pose))
            return "position contains a non-finite x/y/z value";

        const geometry_msgs::msg::Quaternion& quaternion = pose.orientation;
        if (!navigation_demo::math::quaternion_has_finite_components(quaternion))
            return "quaternion contains a non-finite component";

        const double norm_squared = navigation_demo::math::quaternion_norm_squared(quaternion);
        if (!std::isfinite(norm_squared) || norm_squared < navigation_demo::math_constants::kMinimumValidQuaternionNormSquared)
            return "quaternion is degenerate";

        const double norm = std::sqrt(norm_squared);
        if (!std::isfinite(norm) || std::abs(norm - 1.0) > navigation_demo::math_constants::kQuaternionUnitNormTolerance)
            return "quaternion is not normalized";

        // Get rpy //
        const std::optional<navigation_demo::math::RollPitchYaw> rpy = navigation_demo::math::normalized_roll_pitch_yaw(quaternion);
        if (!rpy.has_value())
            return "quaternion does not yield finite roll/pitch/yaw";

        if (std::abs(rpy->roll) > navigation_demo::math_constants::kPlanarOrientationToleranceRad ||
            std::abs(rpy->pitch) > navigation_demo::math_constants::kPlanarOrientationToleranceRad)
            return "quaternion is not planar: roll/pitch exceed the SE(2) tolerance";

        return std::nullopt;

    }

    struct PathProjection{
        bool valid{false};
        double distance{std::numeric_limits<double>::infinity()}; // Point to path
        double s{0.0}; // Projection
        double path_length{0.0};
        std::size_t segment_index{0U}; // Between points
    };

    PathProjection project_point_to_polyline(
        const nav_msgs::msg::Path& path,
        double point_x,
        double point_y,
        double minimum_s = 0.0,
        double maximum_s = std::numeric_limits<double>::infinity()){

        PathProjection result;
        const std::size_t pose_count = path.poses.size();
        if (pose_count == 0 || !std::isfinite(point_x) || !std::isfinite(point_y) ||
            !std::isfinite(minimum_s) || minimum_s < 0.0 || std::isnan(maximum_s))
            return result;

        // Case of 1 pose //
        if (pose_count == 1) {
            const geometry_msgs::msg::Pose& pose = path.poses[0].pose;

            result.path_length = 0.0;
            if (minimum_s <= 0.0 && maximum_s >= 0.0) {
                result.distance = std::hypot(point_x - pose.position.x, point_y - pose.position.y);
                result.s = 0.0;
                result.valid = std::isfinite(result.distance);
            }
            return result;
        }

        // Estimate cumulative distance along the path //
        std::vector<double> cumulative_s(pose_count, 0.0);
        for (std::size_t i = 1; i < pose_count; ++i) {
            const geometry_msgs::msg::Pose& first = path.poses[i - 1].pose;
            const geometry_msgs::msg::Pose& second = path.poses[i].pose;

            const double segment_length = std::hypot(second.position.x - first.position.x,
                                                     second.position.y - first.position.y);
            if (!std::isfinite(segment_length))
                return PathProjection{};

            cumulative_s[i] = cumulative_s[i - 1] + segment_length;
        } // End for

        result.path_length = cumulative_s.back();
        const double clamped_maximum_s = std::min(maximum_s, result.path_length);
        if (minimum_s > clamped_maximum_s) // Can not request such a range to this path
            return result;

        for (std::size_t i = 0; i + 1 < pose_count; ++i) {
            const geometry_msgs::msg::Pose& first = path.poses[i].pose;
            const geometry_msgs::msg::Pose& second = path.poses[i + 1].pose;

            const double start_s = cumulative_s[i];
            const double end_s = cumulative_s[i + 1];
            const double segment_length = end_s - start_s;

            if (end_s < minimum_s)
              continue;
            if (start_s > clamped_maximum_s)
                break;

            // Points close to each other //
            if (segment_length <= 1.0e-12) {

                const double distance = std::hypot(point_x - first.position.x, point_y - first.position.y);

                // Query close to the current point //
                if (std::isfinite(distance) && distance < result.distance) {
                    result.valid = true;
                    result.distance = distance;
                    result.s = start_s;
                    result.segment_index = i;
                }
                continue;
            } // End if

            //  B - A = (dx, dy) directional vector //
            const double dx = second.position.x - first.position.x;
            const double dy = second.position.y - first.position.y;

            // Projection to line //
            double t = ((point_x - first.position.x) * dx + (point_y - first.position.y) * dy) /
                       (segment_length * segment_length);

            // Clip to min/max s //
            const double minimum_t = std::max(0.0, (minimum_s - start_s) / segment_length);
            const double maximum_t = std::min(1.0, (clamped_maximum_s - start_s) / segment_length);
            t = std::clamp(t, minimum_t, maximum_t);

            // Projected points //
            const double projected_x = first.position.x + t * dx;
            const double projected_y = first.position.y + t * dy;

            // Query to projected point //
            const double distance = std::hypot(point_x - projected_x, point_y - projected_y);

            // Closest one //
            if (std::isfinite(distance) && distance < result.distance) {
                result.valid = true;
                result.distance = distance;
                result.s = start_s + t * segment_length;
                result.segment_index = i;
            }
        } // End for

        return result;
    }

    std::uint64_t make_session_id(){
        std::random_device random_device;
        std::uint64_t value = (static_cast<std::uint64_t>(random_device()) << 32U) ^
                               static_cast<std::uint64_t>(random_device());
        if (value == 0)
            value = 1;

        return value;
    }

}  // End Namespace

class GlobalPlanManager final : public rclcpp::Node{
    public:
        GlobalPlanManager(): Node("global_plan_manager"), session_id_(make_session_id()) {

            ////////////
            // Params //
            ////////////

            mission_goal_topic_ = declare_parameter<std::string>("mission_goal_topic", "navigation/goal_pose");
            cancel_topic_ = declare_parameter<std::string>("cancel_topic", "navigation/cancel_goal");

            controller_completion_topic_ = declare_parameter<std::string>("controller_completion_topic",
                                                                          "navigation_controller/completion");
            terminal_replan_request_topic_ =
                declare_parameter<std::string>(
                    "terminal_replan_request_topic",
                    "navigation_controller/terminal_replan_request"
                );
            general_replan_request_topic_ = declare_parameter<std::string>(
                "general_replan_request_topic",
                "navigation_controller/general_replan_request");

            planner_service_ = declare_parameter<std::string>("planner_service",
                                                              "simple_astar_planner_node/make_plan_to");

            global_plan_topic_ = declare_parameter<std::string>("global_plan_topic", "navigation/global_plan");
            global_path_visualization_topic_ = declare_parameter<std::string>("global_path_visualization_topic",
                                                                              "navigation/global_path");
            status_topic_ = declare_parameter<std::string>("status_topic", "navigation/global_plan_status");

            // Grid map //
            require_grid_map_ = declare_parameter<bool>("require_grid_map", true);
            grid_map_topic_ = declare_parameter<std::string>("grid_map_topic", "mola/occupancy_grid");
            grid_map_is_dynamic_ = declare_parameter<bool>("grid_map_is_dynamic", true);
            grid_map_max_age_sec_ = declare_parameter<double>("grid_map_max_age_sec", 2.5);

            global_frame_ = declare_parameter<std::string>("global_frame", "map");
            robot_frame_ = declare_parameter<std::string>("robot_frame", "base_footprint");
            robot_tf_max_age_sec_ = declare_parameter<double>("robot_tf_max_age_sec", 0.50);

            // Main coordinator/supervision loop rate. This is independent from the
            // periodic planner replan rate and grid-path validation rate.
            manager_tick_rate_hz_ = declare_parameter<double>(
              "manager_tick_rate_hz", 5.0);

            periodic_replanning_ = declare_parameter<bool>("periodic_replanning", true);
            replan_rate_hz_ = declare_parameter<double>("replan_rate_hz", 0.5);

            // If path is not safe //
            grid_path_replanning_enabled_ = declare_parameter<bool>("grid_path_replanning_enabled", true);
            grid_path_validation_rate_hz_ = declare_parameter<double>("grid_path_validation_rate_hz", 1.0);

            // Stop replanning near the goal //
            terminal_approach_periodic_replan_suppression_enabled_ = declare_parameter<bool>(
              "terminal_approach_periodic_replan_suppression_enabled", true);

            planner_response_timeout_sec_ = declare_parameter<double>(
              "planner_response_timeout_sec", 2.0);

            max_planning_retries_ = declare_parameter<int>(
              "max_planning_retries", 3);

            minimum_path_poses_ = declare_parameter<int>("minimum_path_poses", 2);

            allow_goal_only_plan_ = declare_parameter<bool>("allow_goal_only_plan", true);

            // Tolerance //
            goal_only_position_tolerance_ = declare_parameter<double>("goal_only_position_tolerance", 0.10);

            // Suppress periodic replanning only //
            terminal_approach_distance_ = declare_parameter<double>(
              "terminal_approach_distance", 0.30);

            // From the second last point //
            terminal_goal_connection_max_distance_ = declare_parameter<double>(
              "terminal_goal_connection_max_distance", 0.075);

            // The configured Simple A* planner appends the requested exact goal as a metadata waypoint. //
            // Keep that pose for endpoint validation, but optionally remove its          //
            // synthetic XY connection before publishing the executable path.             //
            remove_appended_exact_goal_ = declare_parameter<bool>(
              "remove_appended_exact_goal", true);

            // Between two points //
            maximum_path_segment_length_ = declare_parameter<double>(
              "maximum_path_segment_length", 0.50);

            // How far is the robot from projection //
            plan_admission_max_path_deviation_ = declare_parameter<double>(
              "plan_admission_max_path_deviation", 0.50);

            // In the new plan only search within 1 meters projection //
            plan_admission_initial_projection_max_s_ = declare_parameter<double>(
              "plan_admission_initial_projection_max_s", 1.00);

            // Keep active-path projection tied to previously accepted progress so a //
            // self-intersection cannot make closest-point projection jump far ahead. //
            active_path_progress_tracking_enabled_ = declare_parameter<bool>(
              "active_path_progress_tracking_enabled", true);
            active_path_progress_backward_tolerance_m_ = declare_parameter<double>(
              "active_path_progress_backward_tolerance_m", 0.20);
            active_path_progress_max_forward_jump_m_ = declare_parameter<double>(
              "active_path_progress_max_forward_jump_m", 1.00);

            // Near goal can we use the old plan //
            near_goal_retained_path_max_deviation_ = declare_parameter<double>(
              "near_goal_retained_path_max_deviation", 0.15);
            near_goal_retained_path_max_remaining_s_ = declare_parameter<double>(
              "near_goal_retained_path_max_remaining_s", 0.75);

            // The requested goal is the same as the received last point? //
            plan_goal_match_position_tolerance_ = declare_parameter<double>(
              "plan_goal_match_position_tolerance", 0.01);
            plan_goal_match_yaw_tolerance_ = declare_parameter<double>(
              "plan_goal_match_yaw_tolerance", 0.02);

            // Collision checks onto the path //
            enable_grid_path_collision_check_ = declare_parameter<bool>(
              "enable_grid_path_collision_check", true);

            // Strict pre-publication safety gate for normal planner paths. //
            candidate_path_grid_admission_check_enabled_ = declare_parameter<bool>(
              "candidate_path_grid_admission_check_enabled", true);

            grid_collision_occupancy_threshold_ = declare_parameter<int>(
              "grid_collision_occupancy_threshold", 50); // For blocked

            // Policy for OccupancyGrid unknown cells (-1) during manager-side
            // footprint/path admission checks. true preserves the existing
            // fail-closed behavior; false allows unknown cells.
            grid_unknown_is_obstacle_ = declare_parameter<bool>(
              "grid_unknown_is_obstacle", true);

            collision_check_max_translation_step_ = declare_parameter<double>(
              "collision_check_max_translation_step", 0.025);
            collision_check_max_rotation_step_ = declare_parameter<double>(
              "collision_check_max_rotation_step", 0.05);

            // Footprint //
            collision_footprint_front_ = declare_parameter<double>(
              "collision_footprint_front", 0.550);
            collision_footprint_rear_ = declare_parameter<double>(
              "collision_footprint_rear", 0.660);
            collision_footprint_half_width_ = declare_parameter<double>(
              "collision_footprint_half_width", 0.405);

            // ROS 2 Humble's stock nav2_collision_monitor does not publish its internal //
            // STOP/SLOWDOWN action as a ROS topic. Observe the command immediately      //
            // before and after Collision Monitor instead.                               //
            collision_monitor_replanning_enabled_ = declare_parameter<bool>("collision_monitor_replanning_enabled", true);

            collision_monitor_cmd_vel_in_topic_ = declare_parameter<std::string>("collision_monitor_cmd_vel_in_topic",
                                                                                 "navigation_controller/cmd_vel_raw");
            collision_monitor_cmd_vel_out_topic_ = declare_parameter<std::string>("collision_monitor_cmd_vel_out_topic",
                                                                     "navigation_controller/cmd_vel_collision_filtered");

            collision_monitor_stop_replan_delay_sec_ = declare_parameter<double>("collision_monitor_stop_replan_delay_sec", 0.30);
            collision_monitor_replan_min_interval_sec_ = declare_parameter<double>("collision_monitor_replan_min_interval_sec", 1.0);

            collision_monitor_feedback_max_age_sec_ = declare_parameter<double>("collision_monitor_feedback_max_age_sec", 0.30);

            // in vs out //
            collision_monitor_pair_max_skew_sec_ = declare_parameter<double>("collision_monitor_pair_max_skew_sec", 0.10);
            collision_monitor_linear_velocity_epsilon_ = declare_parameter<double>(
              "collision_monitor_linear_velocity_epsilon", 0.01);
            collision_monitor_angular_velocity_epsilon_ = declare_parameter<double>(
              "collision_monitor_angular_velocity_epsilon", 0.005);

            // During slowdown //
            collision_monitor_slowdown_replanning_enabled_ = declare_parameter<bool>(
              "collision_monitor_slowdown_replanning_enabled", false);
            collision_monitor_slowdown_replan_delay_sec_ = declare_parameter<double>(
              "collision_monitor_slowdown_replan_delay_sec", 0.75);

            collision_monitor_slowdown_ratio_threshold_ = declare_parameter<double>(
              "collision_monitor_slowdown_ratio_threshold", 0.95);

            // Collision Monitor performs the immediate stop.                                //
            // Keep a manager-side hold after a persistent STOP so motion cannot resume      //
            // until Collision Monitor is stably clear and the remaining path is proven safe //
            collision_monitor_release_gate_enabled_ = declare_parameter<bool>(
              "collision_monitor_release_gate_enabled", true);

            collision_monitor_release_clear_dwell_sec_ = declare_parameter<double>(
              "collision_monitor_release_clear_dwell_sec", 0.30);

            collision_monitor_protective_hold_topic_ = declare_parameter<std::string>(
              "collision_monitor_protective_hold_topic",
              "navigation/collision_protective_hold");

            validate_parameters();

            ////////////
            // Params //
            ////////////

            tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
            tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

            //////////////////
            // QoS settings //
            //////////////////

            const rclcpp::QoS normal_qos = rclcpp::QoS(rclcpp::KeepLast(5)).reliable();

            // Latched message e.g. global plan //
            rclcpp::QoS latched_qos = rclcpp::QoS(rclcpp::KeepLast(1));
            latched_qos.reliable();
            latched_qos.transient_local();

            rclcpp::QoS grid_qos = rclcpp::QoS(rclcpp::KeepLast(1));
            grid_qos.reliable();
            if (grid_map_is_dynamic_) // Care for current
                grid_qos.durability_volatile();
            else
              grid_qos.transient_local(); // Latched for static

            //////////////////
            // QoS settings //
            //////////////////

            ///////////////
            // Subs/Pubs //
            ///////////////
            goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
              mission_goal_topic_, normal_qos,
              std::bind(&GlobalPlanManager::goal_callback, this, std::placeholders::_1));

            cancel_sub_ = create_subscription<std_msgs::msg::Empty>(
              cancel_topic_, normal_qos,
              std::bind(&GlobalPlanManager::cancel_callback, this, std::placeholders::_1));

            // Feedback from the controller //
            controller_completion_sub_ = create_subscription<navigation_demo::msg::ControllerCompletion>(
              controller_completion_topic_, latched_qos,
              std::bind(
                &GlobalPlanManager::controller_completion_callback,
                this, std::placeholders::_1));

            // Volatile controller event used only when APP has fully stopped and a
            // terminal XY miss is too large for its bounded local recovery.
            terminal_replan_request_sub_ =
                create_subscription<std_msgs::msg::UInt64>(
                    terminal_replan_request_topic_,
                    normal_qos,
                    std::bind(
                        &GlobalPlanManager::terminal_replan_request_callback,
                        this,
                        std::placeholders::_1
                    )
                );
            general_replan_request_sub_ = create_subscription<std_msgs::msg::UInt64>(
                general_replan_request_topic_, normal_qos,
                std::bind(&GlobalPlanManager::general_replan_request_callback,
                          this, std::placeholders::_1));

            // Subscribe to the authoritative occupancy grid. Reject malformed or   //
            // wrong-frame samples, then store the newest valid grid, its freshness //
            // timestamp, and a local revision number for active-path revalidation. //
            if (require_grid_map_) {
                grid_map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
                    grid_map_topic_, grid_qos,

                    [this](nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
                        if (msg->header.frame_id != global_frame_) {
                            RCLCPP_ERROR_THROTTLE(
                                get_logger(), *get_clock(), 5000,
                                "Ignoring planner grid in frame '%s'; expected '%s'.",
                                msg->header.frame_id.c_str(), global_frame_.c_str()
                            );
                            return;
                        }

                        const std::size_t width = static_cast<std::size_t>(msg->info.width);
                        const std::size_t height = static_cast<std::size_t>(msg->info.height);

                        // Protect overflow //
                        if (height != 0 && width > std::numeric_limits<std::size_t>::max() / height){
                            RCLCPP_ERROR_THROTTLE(
                                get_logger(), *get_clock(), 5000,
                                "Ignoring planner grid whose width*height overflows size_t."
                            );
                            return;
                        }

                        const std::size_t expected_cells = width * height;
                        if (expected_cells == 0 || msg->data.size() != expected_cells) {
                                RCLCPP_ERROR_THROTTLE(
                                    get_logger(), *get_clock(), 5000,
                                    "Ignoring empty/malformed planner grid: data=%zu, expected=%zu.",
                                    msg->data.size(), expected_cells
                                );
                                return;
                        }

                        // Sec + nano + type //
                        const rclcpp::Time receive_time = this->now();
                        const rclcpp::Time source_time(msg->header.stamp, this->get_clock()->get_clock_type());

                        {
                            std::lock_guard<std::mutex> lock(state_mutex_);
                            have_grid_map_ = true;
                            latest_grid_map_ = msg;

                            if (source_time.nanoseconds() == 0)
                                last_grid_map_ros_time_ = receive_time;
                            else
                                last_grid_map_ros_time_ = source_time;

                            ++latest_grid_revision_;
                            if (latest_grid_revision_ == 0) // Start with 1
                                latest_grid_revision_ = 1;
                        }
                    } // End if callback
                ); // End of sub
            } // End if require_grid_map_

            RCLCPP_INFO(
                get_logger(),
                "Planner automatic retry policy: up to %d retries after the initial attempt per goal.",
                max_planning_retries_
            );

            if (collision_monitor_replanning_enabled_) {
                // The stock Humble Collision Monitor only exposes velocity in/out. Use //
                // reliable QoS to match its default publisher/subscriber QoS and infer //
                // the safety action from the actual command reduction it applied.      //
                rclcpp::QoS collision_feedback_qos = rclcpp::QoS(rclcpp::KeepLast(1));
                collision_feedback_qos.reliable();

                // Subscription to in and out velocities //
                collision_monitor_cmd_vel_in_sub_ = create_subscription<geometry_msgs::msg::Twist>(
                    collision_monitor_cmd_vel_in_topic_, collision_feedback_qos,

                    [this](geometry_msgs::msg::Twist::SharedPtr msg) {
                        {
                            std::lock_guard<std::mutex> lock(state_mutex_);
                            latest_collision_monitor_cmd_vel_in_ = *msg;
                            last_collision_monitor_cmd_vel_in_ros_time_ = this->now();
                        }
                    }
                );

                collision_monitor_cmd_vel_out_sub_ = create_subscription<geometry_msgs::msg::Twist>(
                    collision_monitor_cmd_vel_out_topic_, collision_feedback_qos,

                    [this](geometry_msgs::msg::Twist::SharedPtr msg) {
                        {
                            std::lock_guard<std::mutex> lock(state_mutex_);
                            latest_collision_monitor_cmd_vel_out_ = *msg;
                            last_collision_monitor_cmd_vel_out_ros_time_ = this->now();
                        }
                    }
                );
            } // End if collision_monitor_replanning_enabled_

            // Global/path and status pub //
            global_plan_pub_ = create_publisher<navigation_demo::msg::GlobalPlan>(global_plan_topic_, latched_qos);

            path_visualization_pub_ = create_publisher<nav_msgs::msg::Path>(global_path_visualization_topic_, latched_qos);

            status_pub_ = create_publisher<std_msgs::msg::String>(status_topic_, latched_qos);

            if (collision_monitor_release_gate_enabled_)
                collision_monitor_protective_hold_pub_ = create_publisher<std_msgs::msg::Bool>(
                                                          collision_monitor_protective_hold_topic_, latched_qos);
            ///////////////
            // Subs/Pubs //
            ///////////////

            // Fail-closed ownership handshake: this manager instance starts with no
            // executable mission or plan. Publish a fresh empty generation immediately
            // so an already-running controller drops any path retained from a previous
            // GlobalPlanManager process instead of waiting for its path-age watchdog.
            const std::uint64_t startup_invalidation_plan_id = publish_empty_plan_generation();

            // Client to path planner //
            planner_client_ = create_client<mrpt_nav_interfaces::srv::MakePlanTo>(planner_service_);

            // Main coordinator/supervision timer. Keep this independent from
            // replan_rate_hz_: lowering the manager tick also lowers timeout,
            // Collision Monitor persistence/release, and readiness-check cadence.
            const auto manager_tick_period =
                std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::duration<double>(1.0 / manager_tick_rate_hz_)
                );

            manager_timer_ = create_wall_timer(
                manager_tick_period,
                std::bind(&GlobalPlanManager::manager_tick, this)
            );

            publish_status("IDLE");

            ///////////
            // COUT //
            //////////
            RCLCPP_INFO(
                get_logger(),
                "Manager execution session=%llu. Completion feedback from any other session is stale.",
                static_cast<unsigned long long>(session_id_)
            );

            RCLCPP_INFO(
                get_logger(),
                "Published startup empty plan generation #%llu; any controller path from a "
                "previous manager instance is invalidated.",
                static_cast<unsigned long long>(startup_invalidation_plan_id)
            );

            RCLCPP_INFO(
                get_logger(),
                "Global plan manager ready: goal='%s', controller_result='%s', planner='%s', "
                "global_plan='%s', path_viz='%s', manager_tick=%.2f Hz, periodic=%s @ %.2f Hz, "
                "grid_path_replanning=%s @ %.2f Hz",
                mission_goal_topic_.c_str(), controller_completion_topic_.c_str(),
                planner_service_.c_str(), global_plan_topic_.c_str(), global_path_visualization_topic_.c_str(),
                manager_tick_rate_hz_,
                periodic_replanning_enabled() ? "true" : "false", replan_rate_hz_,
                grid_path_replanning_enabled_ ? "true" : "false", grid_path_validation_rate_hz_
            );

            RCLCPP_INFO(
                get_logger(),
                "Controller terminal-recovery replan event: '%s' (std_msgs/UInt64 active plan_id).",
                terminal_replan_request_topic_.c_str()
            );

            if (collision_monitor_replanning_enabled_) {
                RCLCPP_INFO(
                    get_logger(),
                    "Collision Monitor event replanning: raw='%s', filtered='%s', "
                    "persistent stop %.2f s, minimum event interval %.2f s%s.",
                    collision_monitor_cmd_vel_in_topic_.c_str(),
                    collision_monitor_cmd_vel_out_topic_.c_str(),
                    collision_monitor_stop_replan_delay_sec_,
                    collision_monitor_replan_min_interval_sec_,
                    collision_monitor_slowdown_replanning_enabled_ ?
                    ", persistent slowdown replanning ENABLED" :
                    ", slowdown observed but does not trigger replanning"
                );

                RCLCPP_INFO(
                    get_logger(),
                    "Collision Monitor protective release gate: %s, hold_topic='%s', "
                    "clear_dwell=%.2f s. After a STOP-triggered replan, motion remains held "
                    "until Collision Monitor stays CLEAR and the remaining active path is "
                    "freshly proven SAFE on the latest authoritative grid.",
                    collision_monitor_release_gate_enabled_ ? "enabled" : "disabled",
                    collision_monitor_protective_hold_topic_.c_str(),
                    collision_monitor_release_clear_dwell_sec_
                );
            }

            if (grid_path_replanning_enabled_) {
                RCLCPP_INFO(
                    get_logger(),
                    "Grid-triggered active-path replanning is ENABLED: each new authoritative "
                    "occupancy-grid revision is checked at up to %.2f Hz against only the "
                    "remaining footprint-swept active path. SAFE revisions keep the current "
                    "plan without calling planner; BLOCKED/UNKNOWN revisions stop execution "
                    "and request a replacement plan. Collision Monitor remains the immediate "
                    "reactive safety layer.",
                    grid_path_validation_rate_hz_
                );
            }

            RCLCPP_INFO(
                get_logger(),
                "Candidate-path latest-grid admission check: %s. When enabled, newly returned "
                "normal planner paths are footprint-swept against the newest authoritative "
                "grid before publication.",
                candidate_path_grid_admission_check_enabled_ ? "enabled" : "disabled"
            );

            RCLCPP_INFO(
                get_logger(),
                "Manager grid collision policy: occupied >= %d is blocked; unknown (-1) is %s.",
                grid_collision_occupancy_threshold_,
                grid_unknown_is_obstacle_ ? "BLOCKED" : "ALLOWED"
            );

            RCLCPP_INFO(
                get_logger(),
                "Active-path monotonic progress tracking: %s, backward tolerance=%.3f m, "
                "maximum forward projection jump=%.3f m. This bounds closest-point search "
                "around previously accepted path progress so self-intersections cannot "
                "silently skip a large unvalidated section.",
                active_path_progress_tracking_enabled_ ? "enabled" : "disabled",
                active_path_progress_backward_tolerance_m_,
                active_path_progress_max_forward_jump_m_
            );

            RCLCPP_INFO(
                get_logger(),
                "Goal-only plans: %s, robot admission tolerance=%.3f m "
                "(keep equal to the controller goal_position_tolerance).",
                allow_goal_only_plan_ ? "enabled" : "disabled", goal_only_position_tolerance_
            );

            RCLCPP_INFO(
                get_logger(),
                "Terminal approach periodic-replan suppression: %s in (%.3f, %.3f] m. "
                "Collision Monitor event replanning remains enabled as the safety override.",
                terminal_approach_periodic_replan_suppression_enabled_ ? "enabled" : "disabled",
                goal_only_position_tolerance_, terminal_approach_distance_
            );

            RCLCPP_INFO(
                get_logger(),
                "Near-goal failed-replan retention fallback uses the same terminal window "
                "(%.3f, %.3f] m. A failed planner response never refreshes retained-plan age.",
                goal_only_position_tolerance_, terminal_approach_distance_
            );

            RCLCPP_INFO(
                get_logger(),
                "Terminal exact-goal connection must be <= %.3f m in XY from the "
                "penultimate planner waypoint to the final goal waypoint.",
                terminal_goal_connection_max_distance_
            );

            RCLCPP_INFO(
                get_logger(),
                "planner-appended exact-goal removal: %s. When enabled, the exact goal is "
                "validated first, its XY pose is removed, and its yaw is retained on "
                "the final executable planner waypoint.",
                remove_appended_exact_goal_ ? "enabled" : "disabled"
            );

            RCLCPP_INFO(
                get_logger(),
                "Planner endpoint must match the active goal within %.3f m (xy/z) and %.3f rad yaw.",
                plan_goal_match_position_tolerance_, plan_goal_match_yaw_tolerance_
            );

            if (require_grid_map_) {
                RCLCPP_INFO(
                    get_logger(),
                    "Manager authoritative grid subscription: "
                    "'%s', QoS=reliable/%s",
                    grid_map_topic_.c_str(), grid_map_is_dynamic_ ? "volatile" : "transient_local"
                );
            }
        } // End constructor

    private:

        /////////////////////
        // Data structures //
        /////////////////////

        // Why we request a plan //
        enum class PlanRequestReason {
            INITIAL,
            PERIODIC,
            COLLISION_MONITOR,
            NEW_GOAL,
            TERMINAL_RECOVERY,
            PLANNER_RESTART_RECOVERY,
            OTHER
        };

        enum class CollisionMonitorEffect{
            UNKNOWN,
            CLEAR,
            SLOWDOWN,
            STOP
        };

        // Data are available //
        struct ReadinessResult {
            bool ready{true};
            std::string status{"READY"};
        };

        struct RobotPose2D {
            double x{0.0};
            double y{0.0};
            double yaw{0.0};
        };

        // Frequently used vars during collision checking - grid //
        struct GridCollisionContext {
            const nav_msgs::msg::OccupancyGrid * grid{nullptr}; // Do not modify data

            double resolution{0.0};
            double origin_x{0.0};
            double origin_y{0.0};
            double origin_yaw{0.0};

            double cos_origin{1.0};
            double sin_origin{0.0};

            double search_radius{0.0};

            double front{0.0};
            double rear{0.0};
            double half_width{0.0};
        };


        // During one check //
        enum class GridPathCheckResult {
            CLEAR,
            COLLISION,
            OUT_OF_BOUNDS,
            INVALID_GRID,
            INVALID_PATH_GEOMETRY
        };

        // During collision checking - path //
        enum class ActivePathSafety {
            SAFE,
            BLOCKED,
            UNKNOWN
        };

        // What error happened - during path check //
        enum class ActivePathValidationCode {
            NONE,
            CHECK_DISABLED,
            NO_ACTIVE_PLAN,
            GOAL_GENERATION_MISMATCH,
            GRID_UNAVAILABLE,
            ROBOT_POSE_UNAVAILABLE,
            PROGRESS_UNAVAILABLE,
            PROJECTION_INVALID,
            PATH_DEVIATION_TOO_LARGE,
            SNAPSHOT_SUPERSEDED,
            COLLISION_DETECTED,
            OUT_OF_BOUNDS,
            INVALID_GRID,
            INVALID_PATH_GEOMETRY
        };

        struct ActivePathValidationResult {
            ActivePathSafety safety{ActivePathSafety::UNKNOWN};
            ActivePathValidationCode code{ActivePathValidationCode::NONE};

            // Stats //
            double path_deviation{std::numeric_limits<double>::quiet_NaN()};
            double remaining_path_length{std::numeric_limits<double>::quiet_NaN()};
            nav_msgs::msg::OccupancyGrid::SharedPtr validated_grid{};
            std::optional<std::uint64_t> validated_plan_id{};
            std::optional<std::uint64_t> validated_grid_revision{};
        };

        // To string //
        static const char* active_path_validation_code_name(ActivePathValidationCode code) {

            switch (code) {
                case ActivePathValidationCode::NONE: return "NONE";
                case ActivePathValidationCode::CHECK_DISABLED: return "CHECK_DISABLED";
                case ActivePathValidationCode::NO_ACTIVE_PLAN: return "NO_ACTIVE_PLAN";
                case ActivePathValidationCode::GOAL_GENERATION_MISMATCH: return "GOAL_GENERATION_MISMATCH";
                case ActivePathValidationCode::GRID_UNAVAILABLE: return "GRID_UNAVAILABLE";
                case ActivePathValidationCode::ROBOT_POSE_UNAVAILABLE: return "ROBOT_POSE_UNAVAILABLE";
                case ActivePathValidationCode::PROGRESS_UNAVAILABLE: return "PROGRESS_UNAVAILABLE";
                case ActivePathValidationCode::PROJECTION_INVALID: return "PROJECTION_INVALID";
                case ActivePathValidationCode::PATH_DEVIATION_TOO_LARGE: return "PATH_DEVIATION_TOO_LARGE";
                case ActivePathValidationCode::SNAPSHOT_SUPERSEDED: return "SNAPSHOT_SUPERSEDED";
                case ActivePathValidationCode::COLLISION_DETECTED: return "COLLISION_DETECTED";
                case ActivePathValidationCode::OUT_OF_BOUNDS: return "OUT_OF_BOUNDS";
                case ActivePathValidationCode::INVALID_GRID: return "INVALID_GRID";
                case ActivePathValidationCode::INVALID_PATH_GEOMETRY: return "INVALID_PATH_GEOMETRY";
            }

            return "UNKNOWN";
        }

        // Path planner vs manager regarding plan/endpoint mismatch //
        struct PlanValidationResult {
            bool valid{true};
            std::string status{"VALID"};
            std::string detail;
            double position_error{0.0};
            double height_error{0.0};
            double yaw_error{0.0};
        };

        // If robot close to the goal skip path planner and publish goal //
        enum class GoalOnlyPrecheckResult {
            CONTINUE_WITH_PLANNER,  // Goal-only not used; continue with normal planner planning
            PUBLISHED,          // Goal-only plan was valid and already published
            FAILED              // Goal-only precheck failed; stop this planning attempt
        };
        /////////////////////
        // Data structures //
        /////////////////////


        void validate_parameters() const {
            if (
                mission_goal_topic_.empty() || cancel_topic_.empty() ||
                controller_completion_topic_.empty() ||
                terminal_replan_request_topic_.empty() ||
                general_replan_request_topic_.empty() ||
                planner_service_.empty() ||
                global_plan_topic_.empty() || global_path_visualization_topic_.empty() ||
                status_topic_.empty())
                throw std::invalid_argument("navigation topics and planner_service must not be empty");

            if (global_plan_topic_ == global_path_visualization_topic_)
                throw std::invalid_argument(
                    "global_plan_topic and global_path_visualization_topic must be distinct");

            if (global_frame_.empty() || robot_frame_.empty())
                throw std::invalid_argument("global_frame and robot_frame must not be empty");

            if (require_grid_map_ && grid_map_topic_.empty())
                throw std::invalid_argument("grid_map_topic must not be empty when require_grid_map=true");

            if (!std::isfinite(grid_map_max_age_sec_) || grid_map_max_age_sec_ <= 0.0)
                throw std::invalid_argument("grid_map_max_age_sec must be > 0");

            if (!std::isfinite(robot_tf_max_age_sec_) || robot_tf_max_age_sec_ <= 0.0)
                throw std::invalid_argument("robot_tf_max_age_sec must be > 0");

            if (
                !std::isfinite(manager_tick_rate_hz_) ||
                manager_tick_rate_hz_ <= 0.0 ||
                manager_tick_rate_hz_ > 20.0)
                throw std::invalid_argument("manager_tick_rate_hz must be in (0, 20]");

            if (!std::isfinite(replan_rate_hz_) || replan_rate_hz_ <= 0.0 || replan_rate_hz_ > 20.0)
                throw std::invalid_argument("replan_rate_hz must be in (0, 20]");

            if (
                !std::isfinite(grid_path_validation_rate_hz_) ||
                grid_path_validation_rate_hz_ <= 0.0 || grid_path_validation_rate_hz_ > 10.0)
                throw std::invalid_argument("grid_path_validation_rate_hz must be in (0, 10]");

            if (
                grid_path_replanning_enabled_ &&
                (!require_grid_map_ || !grid_map_is_dynamic_ || !enable_grid_path_collision_check_))
                throw std::invalid_argument(
                    "grid_path_replanning_enabled=true requires require_grid_map=true, "
                    "grid_map_is_dynamic=true, and enable_grid_path_collision_check=true");

            if (
                collision_monitor_release_gate_enabled_ &&
                !collision_monitor_replanning_enabled_)
                throw std::invalid_argument(
                    "collision_monitor_release_gate_enabled=true requires "
                    "collision_monitor_replanning_enabled=true");

            if (collision_monitor_replanning_enabled_) {
                if (
                    collision_monitor_cmd_vel_in_topic_.empty() ||
                    collision_monitor_cmd_vel_out_topic_.empty())
                    throw std::invalid_argument(
                        "Collision Monitor velocity feedback topics must not be empty when "
                        "collision_monitor_replanning_enabled=true");

                if (collision_monitor_cmd_vel_in_topic_ == collision_monitor_cmd_vel_out_topic_)
                    throw std::invalid_argument(
                        "collision_monitor_cmd_vel_in_topic and "
                        "collision_monitor_cmd_vel_out_topic must be distinct");

                if (
                    !std::isfinite(collision_monitor_stop_replan_delay_sec_) ||
                    collision_monitor_stop_replan_delay_sec_ <= 0.0)
                    throw std::invalid_argument(
                        "collision_monitor_stop_replan_delay_sec must be > 0");

                if (
                    !std::isfinite(collision_monitor_replan_min_interval_sec_) ||
                    collision_monitor_replan_min_interval_sec_ <= 0.0)
                    throw std::invalid_argument(
                        "collision_monitor_replan_min_interval_sec must be > 0");

                if (
                    !std::isfinite(collision_monitor_feedback_max_age_sec_) ||
                    collision_monitor_feedback_max_age_sec_ <= 0.0)
                    throw std::invalid_argument(
                        "collision_monitor_feedback_max_age_sec must be > 0");

                if (
                    !std::isfinite(collision_monitor_pair_max_skew_sec_) ||
                    collision_monitor_pair_max_skew_sec_ <= 0.0 ||
                    collision_monitor_pair_max_skew_sec_ > collision_monitor_feedback_max_age_sec_)
                    throw std::invalid_argument(
                        "collision_monitor_pair_max_skew_sec must be in "
                        "(0, collision_monitor_feedback_max_age_sec]");

                if (
                    !std::isfinite(collision_monitor_linear_velocity_epsilon_) ||
                    collision_monitor_linear_velocity_epsilon_ <= 0.0 ||
                    !std::isfinite(collision_monitor_angular_velocity_epsilon_) ||
                    collision_monitor_angular_velocity_epsilon_ <= 0.0)
                    throw std::invalid_argument(
                        "Collision Monitor velocity epsilons must be > 0");

                if (
                    !std::isfinite(collision_monitor_slowdown_replan_delay_sec_) ||
                    collision_monitor_slowdown_replan_delay_sec_ <= 0.0)
                    throw std::invalid_argument(
                        "collision_monitor_slowdown_replan_delay_sec must be > 0");

                if (
                    !std::isfinite(collision_monitor_slowdown_ratio_threshold_) ||
                    collision_monitor_slowdown_ratio_threshold_ <= 0.0 ||
                    collision_monitor_slowdown_ratio_threshold_ >= 1.0)
                    throw std::invalid_argument(
                        "collision_monitor_slowdown_ratio_threshold must be in (0, 1)");

                if (collision_monitor_release_gate_enabled_) {
                    if (collision_monitor_protective_hold_topic_.empty())
                        throw std::invalid_argument(
                            "collision_monitor_protective_hold_topic must not be empty when "
                            "collision_monitor_release_gate_enabled=true");

                    if (
                        !std::isfinite(collision_monitor_release_clear_dwell_sec_) ||
                        collision_monitor_release_clear_dwell_sec_ <= 0.0)
                        throw std::invalid_argument(
                            "collision_monitor_release_clear_dwell_sec must be > 0");

                    if (!require_grid_map_ || !enable_grid_path_collision_check_)
                        throw std::invalid_argument(
                            "collision_monitor_release_gate_enabled=true requires "
                            "require_grid_map=true and enable_grid_path_collision_check=true");
                }
            }

            if (!std::isfinite(planner_response_timeout_sec_) || planner_response_timeout_sec_ <= 0.0)
                throw std::invalid_argument("planner_response_timeout_sec must be > 0");

            if (max_planning_retries_ < 0)
                throw std::invalid_argument("max_planning_retries must be >= 0");

            if (minimum_path_poses_ < 2)
                throw std::invalid_argument("minimum_path_poses must be >= 2");

            if (!std::isfinite(goal_only_position_tolerance_) || goal_only_position_tolerance_ <= 0.0)
                throw std::invalid_argument("goal_only_position_tolerance must be > 0");

            if (
                !std::isfinite(terminal_goal_connection_max_distance_) ||
                terminal_goal_connection_max_distance_ <= 0.0)
                throw std::invalid_argument("terminal_goal_connection_max_distance must be > 0");

            if (!std::isfinite(maximum_path_segment_length_) || maximum_path_segment_length_ <= 0.0)
                throw std::invalid_argument("maximum_path_segment_length must be > 0");

            if (
                !std::isfinite(plan_admission_max_path_deviation_) ||
                plan_admission_max_path_deviation_ <= 0.0)
                throw std::invalid_argument("plan_admission_max_path_deviation must be > 0");

            if (
                !std::isfinite(plan_admission_initial_projection_max_s_) ||
                plan_admission_initial_projection_max_s_ <= 0.0)
                throw std::invalid_argument("plan_admission_initial_projection_max_s must be > 0");

            if (
                !std::isfinite(active_path_progress_backward_tolerance_m_) ||
                active_path_progress_backward_tolerance_m_ < 0.0)
                throw std::invalid_argument(
                    "active_path_progress_backward_tolerance_m must be >= 0");

            if (
                !std::isfinite(active_path_progress_max_forward_jump_m_) ||
                active_path_progress_max_forward_jump_m_ <= 0.0)
                throw std::invalid_argument(
                    "active_path_progress_max_forward_jump_m must be > 0");

            if (
                !std::isfinite(terminal_approach_distance_) ||
                terminal_approach_distance_ <= goal_only_position_tolerance_)
                throw std::invalid_argument(
                    "terminal_approach_distance must be greater than "
                    "goal_only_position_tolerance");

            if (terminal_approach_periodic_replan_suppression_enabled_ &&
                periodic_replanning_){
                if (!allow_goal_only_plan_)
                    throw std::invalid_argument(
                        "terminal_approach_periodic_replan_suppression_enabled=true "
                        "requires allow_goal_only_plan=true");

                if (!collision_monitor_replanning_enabled_)
                    throw std::invalid_argument(
                        "terminal_approach_periodic_replan_suppression_enabled=true "
                        "requires collision_monitor_replanning_enabled=true so a persistent "
                        "protective stop can override suppression and request a replan");
            }

            if (
                !std::isfinite(near_goal_retained_path_max_deviation_) ||
                near_goal_retained_path_max_deviation_ <= 0.0)
                throw std::invalid_argument("near_goal_retained_path_max_deviation must be > 0");

            if (
                !std::isfinite(near_goal_retained_path_max_remaining_s_) ||
                near_goal_retained_path_max_remaining_s_ <= 0.0)
                throw std::invalid_argument("near_goal_retained_path_max_remaining_s must be > 0");

            if (
                !std::isfinite(plan_goal_match_position_tolerance_) ||
                plan_goal_match_position_tolerance_ <= 0.0)
                throw std::invalid_argument("plan_goal_match_position_tolerance must be > 0");

            if (
                !std::isfinite(plan_goal_match_yaw_tolerance_) ||
                plan_goal_match_yaw_tolerance_ <= 0.0 ||
                plan_goal_match_yaw_tolerance_ > navigation_demo::math_constants::kPi)
                throw std::invalid_argument("plan_goal_match_yaw_tolerance must be in (0, pi]");

            if (
                grid_collision_occupancy_threshold_ < 1 ||
                grid_collision_occupancy_threshold_ > 100)
                throw std::invalid_argument(
                    "grid_collision_occupancy_threshold must be in [1, 100]");

            if (
                !std::isfinite(collision_check_max_translation_step_) ||
                collision_check_max_translation_step_ <= 0.0)
                throw std::invalid_argument("collision_check_max_translation_step must be > 0");

            if (
                !std::isfinite(collision_check_max_rotation_step_) ||
                collision_check_max_rotation_step_ <= 0.0)
                throw std::invalid_argument("collision_check_max_rotation_step must be > 0");

            if (
                !std::isfinite(collision_footprint_front_) || collision_footprint_front_ <= 0.0 ||
                !std::isfinite(collision_footprint_rear_) || collision_footprint_rear_ <= 0.0 ||
                !std::isfinite(collision_footprint_half_width_) || collision_footprint_half_width_ <= 0.0)
                throw std::invalid_argument("collision footprint dimensions must all be > 0");

            if (enable_grid_path_collision_check_ && !require_grid_map_)
                throw std::invalid_argument(
                    "enable_grid_path_collision_check requires require_grid_map=true");

            if (
                candidate_path_grid_admission_check_enabled_ &&
                (!require_grid_map_ || !enable_grid_path_collision_check_))
                throw std::invalid_argument(
                    "candidate_path_grid_admission_check_enabled=true requires "
                    "require_grid_map=true and enable_grid_path_collision_check=true");
        } // End validate_parameters

        ////////////////////
        // Planning Logic //
        ////////////////////

        //////////////////////
        // Planning helpers //
        //////////////////////
        void publish_status(const std::string& status) {
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                if (status == last_status_)
                    return;
                last_status_ = status;
            } // End lock

           std_msgs::msg::String msg;
           msg.data = status;
           status_pub_->publish(msg);
        }

        void publish_empty_plan_generation(std::uint64_t invalidation_plan_id) {
            const rclcpp::Time stamp = this->now();

            nav_msgs::msg::Path empty_path;
            empty_path.header.frame_id = global_frame_;
            empty_path.header.stamp = stamp;

            navigation_demo::msg::GlobalPlan invalidation;
            invalidation.session_id = session_id_;
            invalidation.plan_id = invalidation_plan_id;
            invalidation.path = empty_path;

            global_plan_pub_->publish(invalidation);
            path_visualization_pub_->publish(empty_path);
        }

        // Controller should stop -> empty plan //
        std::uint64_t publish_empty_plan_generation() {
            std::uint64_t invalidation_plan_id = 0;

            {
              std::lock_guard<std::mutex> lock(state_mutex_);
              invalidation_plan_id = ++plan_id_;
            } // End lock

            publish_empty_plan_generation(invalidation_plan_id);

            return invalidation_plan_id;
        }

        void invalidate_active_plan(const std::string& status, bool force_generation) {
            bool publish_empty_generation = force_generation;
            std::uint64_t invalidation_plan_id = 0;

            // force_generation -> publish empty plan //

            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                publish_empty_generation = publish_empty_generation || active_plan_valid_;
                active_plan_valid_ = false;
                active_plan_id_.reset();
                active_plan_goal_generation_.reset();
                active_plan_validated_grid_revision_.reset();
                active_plan_progress_s_.reset();
                active_plan_path_ = nav_msgs::msg::Path{};
                last_plan_ros_time_.reset();

                // Empty plan id //
                if (publish_empty_generation)
                    invalidation_plan_id = ++plan_id_;

            } // End lock

            if (publish_empty_generation)
                publish_empty_plan_generation(invalidation_plan_id);

            publish_status(status);
        } // End func invalidate_active_plan

        void handle_planning_failure(const std::string& status){
            // Do not force a new empty-plan generation if there is no currently active executable plan. //
            invalidate_active_plan(status, false);
        }
        
        // Make an unresolved current goal immediately eligible for another planning  //
        // attempt, but only when no planner request or restart recovery already owns //
        // that work. This keeps recovery independent of periodic replanning.         //
        void make_idle_goal_retry_eligible() {

            std::lock_guard<std::mutex> lock(state_mutex_);

            if (
                have_goal_ &&
                !request_in_flight_ &&
                !planner_restart_required_ &&
                !planning_retry_limit_reached_)
            {
                last_request_ros_time_.reset();
            }
        }

        // Schedule one bounded automatic retry for a completed planner-attempt failure. //
        // max_planning_retries=3 means one initial attempt plus at most three retries.  //
        bool schedule_bounded_planning_retry(const std::string& failure_status) {
            int retry_number = 0;
            bool retry_limit_reached = false;

            {
                std::lock_guard<std::mutex> lock(state_mutex_);

                if (
                    !have_goal_ ||
                    request_in_flight_ ||
                    planner_restart_required_ ||
                    planning_retry_limit_reached_)
                {
                    return false;
                }

                if (planning_retry_count_ >= max_planning_retries_) {
                    planning_retry_limit_reached_ = true;
                    retry_limit_reached = true;
                }
                else {
                    ++planning_retry_count_;
                    retry_number = planning_retry_count_;
                    last_request_ros_time_.reset();
                }
            }

            if (retry_limit_reached) {
                RCLCPP_ERROR(
                    get_logger(),
                    "Planning retry limit reached after %d retries for current goal; "
                    "last failure=%s. Robot remains stopped until a new goal is received.",
                    max_planning_retries_,
                    failure_status.c_str()
                );

                // Retry exhaustion is a terminal fail-closed state for this goal. //
                // Remove any still-executable retained plan before latching here. //
                invalidate_active_plan("PLANNING_RETRY_LIMIT_REACHED", false);

                return false;
            }

            RCLCPP_WARN(
                get_logger(),
                "Scheduling planning retry %d/%d after %s.",
                retry_number,
                max_planning_retries_,
                failure_status.c_str()
            );

            return true;
        }

        bool periodic_replanning_enabled() const {
            return periodic_replanning_;
        }

        // Can we ping the robot pose, and grid ? //
        ReadinessResult planning_inputs_ready() {
            const rclcpp::Time now = this->now();
            bool have_grid = false;
            std::optional<rclcpp::Time> grid_stamp;

            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                have_grid = have_grid_map_;
                grid_stamp = last_grid_map_ros_time_;
            }

            if (require_grid_map_) {

                // No map available //
                if (!have_grid || !grid_stamp.has_value()) {
                    RCLCPP_WARN_THROTTLE(
                        get_logger(), *get_clock(), 5000,
                        "Waiting for OccupancyGrid on '%s'.", grid_map_topic_.c_str()
                    );

                    return {false, "WAITING_FOR_GRID_MAP"};
                }

                if (grid_map_is_dynamic_) {
                    const double age = (now - grid_stamp.value()).seconds();

                    // Dynamic map is old //
                    if (age < 0.0 || age > grid_map_max_age_sec_) {
                        RCLCPP_WARN_THROTTLE(
                            get_logger(), *get_clock(), 2000,
                            "Dynamic OccupancyGrid is stale: age=%.3f s, limit=%.3f s.",
                            age, grid_map_max_age_sec_
                        );

                      return {false, "STALE_GRID_MAP"};
                    }
                }
            } // We have a map

            // Can not read the pose of the robot //
            std::string robot_pose_failure;
            if (!lookup_fresh_robot_pose(robot_pose_failure).has_value()) {
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 2000,
                    "Robot pose is not safe for planning (%s); require fresh finite planar TF %s -> %s.",
                    robot_pose_failure.c_str(), global_frame_.c_str(), robot_frame_.c_str()
                );

                return {false, robot_pose_failure};
            }

            return {true, "READY"};
        } // End of planning_inputs_ready

        // Read robot pose //
        std::optional<RobotPose2D> lookup_fresh_robot_pose(std::string& failure_status) {
            try {
                const rclcpp::Time now = this->now();
                const geometry_msgs::msg::TransformStamped robot_transform_in_global_frame = tf_buffer_->lookupTransform(global_frame_,
                                                                                   robot_frame_, tf2::TimePointZero);

                // Time of current translation //
                const rclcpp::Time transform_time(robot_transform_in_global_frame.header.stamp, this->get_clock()->get_clock_type());

                if (transform_time.nanoseconds() == 0 && now.nanoseconds() > 0) {
                    failure_status = "STALE_ROBOT_TF";
                    return std::nullopt;
                }

                const double age = (now - transform_time).seconds();
                if (!std::isfinite(age) || age < 0.0 || age > robot_tf_max_age_sec_) {
                    failure_status = "STALE_ROBOT_TF";
                    return std::nullopt;
                }

                const geometry_msgs::msg::Vector3& translation = robot_transform_in_global_frame.transform.translation;
                if (
                    !std::isfinite(translation.x) || !std::isfinite(translation.y) ||
                    !std::isfinite(translation.z)) {
                    failure_status = "INVALID_ROBOT_TF";
                    return std::nullopt;
                }

                const std::optional<double> yaw = navigation_demo::math::planar_quaternion_yaw(
                    robot_transform_in_global_frame.transform.rotation);

                if (!yaw.has_value()) {
                    failure_status = "NONPLANAR_ROBOT_TF";
                    return std::nullopt;
                }

                // Get robot pose2D //
                return RobotPose2D{translation.x, translation.y, yaw.value()};
            }
            catch (const tf2::TransformException &) {
                failure_status = "WAITING_FOR_ROBOT_TF";
                return std::nullopt;
            }
        } // End of lookup_fresh_robot_pose

        static PlanRequestReason classify_plan_request_reason(const char* reason) {
            if (reason == nullptr)
                return PlanRequestReason::OTHER;

            const std::string reason_text(reason);
            if (reason_text == "PERIODIC_REPLAN")
                return PlanRequestReason::PERIODIC;

            if (
                reason_text == "COLLISION_MONITOR_STOP" ||
                reason_text == "COLLISION_MONITOR_SLOWDOWN")
                return PlanRequestReason::COLLISION_MONITOR;

            if (reason_text == "NEW_GOAL")
                return PlanRequestReason::NEW_GOAL;

            if (reason_text == "CONTROLLER_TERMINAL_RECOVERY")
                return PlanRequestReason::TERMINAL_RECOVERY;

            if (reason_text == "PLANNER_RESTART_RECOVERY")
                return PlanRequestReason::PLANNER_RESTART_RECOVERY;

            if (reason_text == "INITIAL_RETRY")
                return PlanRequestReason::INITIAL;

            return PlanRequestReason::OTHER;
        } // End of func classify_plan_request_reason

        // If robot close to the goal skip path planner and publish goal //
        GoalOnlyPrecheckResult maybe_publish_direct_goal_only_plan(const geometry_msgs::msg::PoseStamped& goal, const char* reason) {
            if (!allow_goal_only_plan_)
                return GoalOnlyPrecheckResult::CONTINUE_WITH_PLANNER;

            // The mission goal itself must still pass the same finite endpoint checks //
            const PlanValidationResult endpoint_validation = validate_plan_endpoint(goal.pose);
            if (!endpoint_validation.valid) {
                RCLCPP_ERROR(
                    get_logger(),
                    "Cannot publish direct goal-only plan: active goal endpoint is invalid (%s).",
                    endpoint_validation.detail.c_str()
                 );

                invalidate_active_plan(endpoint_validation.status, true);

                return GoalOnlyPrecheckResult::FAILED;
            }

            const PlanValidationResult validation = validate_goal_only_plan(goal.pose);

            if (!validation.valid) {

                // Goal-only execution is either unnecessary because translation is still  //
                // required, or unsafe because the direct in-place rotation is blocked. In //
                // either case, let planner search for a normal translational approach.     //
                if (
                    validation.status == "PLAN_REJECTED_GOAL_ONLY_TOO_FAR" ||
                    validation.status == "PLAN_REJECTED_GOAL_ONLY_ROTATION_BLOCKED") {
                    if (validation.status == "PLAN_REJECTED_GOAL_ONLY_ROTATION_BLOCKED") {
                        RCLCPP_WARN(
                            get_logger(),
                            "Direct goal-only execution rejected because the required in-place "
                            "rotation is blocked. Falling back to planner for a translational "
                            "approach to the same goal."
                        );
                    }
            
                    return GoalOnlyPrecheckResult::CONTINUE_WITH_PLANNER;
                }

                // Missing/stale/invalid safety evidence is not permission to move. //
                RCLCPP_WARN(
                    get_logger(),
                    "Direct goal-only admission could not be evaluated safely: %s.",
                    validation.detail.c_str()
                );

                handle_planning_failure(validation.status);

                return GoalOnlyPrecheckResult::FAILED;
            }

            // Build one-pose path //
            const rclcpp::Time stamp = this->now();

            nav_msgs::msg::Path path;
            path.header.frame_id = global_frame_;
            path.header.stamp = stamp;
            path.poses.resize(1);
            path.poses.front().header = path.header;
            path.poses.front().pose = goal.pose;

            // Build our custom message //
            navigation_demo::msg::GlobalPlan plan_msg;
            plan_msg.session_id = session_id_;
            plan_msg.path = path;

            {
                std::lock_guard<std::mutex> lock(state_mutex_);

                if (!have_goal_)
                    return GoalOnlyPrecheckResult::FAILED;

                // Updated shared vars //
                plan_msg.plan_id = ++plan_id_;
                active_plan_valid_ = true;
                active_plan_id_ = plan_msg.plan_id;
                active_plan_goal_generation_ = goal_generation_;
                active_plan_path_ = path;
                active_plan_progress_s_.reset();

                // A successfully accepted plan clears consecutive planner-failure retries. //
                planning_retry_count_ = 0;
                planning_retry_limit_reached_ = false;

                // Validate later the path //
                active_plan_validated_grid_revision_.reset();
                
                // A newly activated plan must not inherit the previous plan's grid-validation //
                // cooldown. Allow it to be checked against the newest grid immediately.       //
                last_grid_path_validation_steady_time_.reset();
                
                last_plan_ros_time_ = stamp;

                // Hack -> no need to ask the path planner for a plan we created a goal plan here //
                last_request_ros_time_ = stamp;
            } // End lock

            // Publish plan + viz //
            global_plan_pub_->publish(plan_msg);
            path_visualization_pub_->publish(path);

            publish_status("ACTIVE_GOAL_ONLY_PLAN");

            RCLCPP_INFO(
                get_logger(),
                "Published direct goal-only plan #%llu for %s without calling planner: "
                "translation is already within %.3f m tolerance.",
                static_cast<unsigned long long>(plan_msg.plan_id), reason,
                goal_only_position_tolerance_
             );

            return GoalOnlyPrecheckResult::PUBLISHED;
        } // End of func maybe_publish_direct_goal_only_plan

        // Planner retruned no path near goal, can we continue with the old plan //
        bool can_retain_active_plan_after_near_goal_no_path(double& robot_goal_distance) {

            // Local snapshot //
            geometry_msgs::msg::PoseStamped goal;
            nav_msgs::msg::Path retained_path;
            std::optional<double> retained_progress_s;
            bool active_plan_valid = false;
            bool same_goal_generation = false;

            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                if (!have_goal_)
                    return false;

                goal = active_goal_;
                retained_path = active_plan_path_;
                retained_progress_s = active_plan_progress_s_;
                active_plan_valid = active_plan_valid_;

                // Plan and goal match ? //
                same_goal_generation = active_plan_goal_generation_.has_value() &&
                                       active_plan_goal_generation_.value() == goal_generation_;
            } // End lock

            // Plan is invalid - other function takes care only-goal plans //
            if (!active_plan_valid || retained_path.poses.size() <= 1 || !same_goal_generation)
                return false;

            // Get robot pose //
            std::string robot_pose_failure;
            const std::optional<RobotPose2D> robot_pose = lookup_fresh_robot_pose(robot_pose_failure);
            if (!robot_pose.has_value())
                return false;

            robot_goal_distance = std::hypot(
              robot_pose->x - goal.pose.position.x,
              robot_pose->y - goal.pose.position.y);

            // When old plan is allowed to be valid //
            if (!std::isfinite(robot_goal_distance) ||
                robot_goal_distance <= goal_only_position_tolerance_ ||
                robot_goal_distance > terminal_approach_distance_)
                return false;

            // Retain the old path only if the robot is still geometrically attached to //
            // the final portion of that exact path. This rejects the important case    //
            // where the base was displaced sideways while remaining close to the goal. //
            const PathProjection projection =
                project_active_path_with_progress_window(
                    retained_path,
                    robot_pose->x,
                    robot_pose->y,
                    retained_progress_s
                );
            if (!projection.valid || projection.distance > near_goal_retained_path_max_deviation_ ||
                projection.path_length - projection.s > near_goal_retained_path_max_remaining_s_) {
                RCLCPP_WARN(
                    get_logger(),
                    "Near-goal NO_PATH retention rejected by path-continuity gate: "
                    "deviation=%.3f m (limit %.3f), remaining_s=%.3f m (limit %.3f).",
                    projection.distance, near_goal_retained_path_max_deviation_,
                    projection.path_length - projection.s, near_goal_retained_path_max_remaining_s_
                );
                return false;
            }

            // Collision checking //
            const ActivePathValidationResult validation = validate_remaining_active_path_on_latest_grid();
            if (validation.safety != ActivePathSafety::SAFE) {
                RCLCPP_WARN(
                    get_logger(),
                    "Near-goal NO_PATH retention rejected because the remaining retained "
                    "path is not proven clear on the latest authoritative grid (reason=%s).",
                    active_path_validation_code_name(validation.code)
                );
                return false;
            }

            // Can use the old plan :) //
            return true;

        } // End func can_retain_active_plan_after_near_goal_no_path


        // Stop tracking the current request //
        void clear_in_flight_request_locked() {
            request_in_flight_ = false;
            in_flight_result_obsolete_ = false;
            in_flight_timeout_reported_ = false;
            in_flight_request_reason_.reset();
            in_flight_goal_generation_.reset();
            request_start_ros_time_.reset();
            in_flight_request_id_.reset();
            in_flight_request_token_.reset();
        } // end func clear_in_flight_request_locked

        // Request is running but skip it //
        void mark_in_flight_result_obsolete() {
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                if (!request_in_flight_ || in_flight_result_obsolete_)
                    return;

                in_flight_result_obsolete_ = true;
                ++request_token_;
            } // End lock
        } // End func mark_in_flight_result_obsolete

        // The currently outstanding request has exceeded its allowed time. Mark it timed out, //
        // and make sure its eventual response cannot be accepted.                             //
        bool mark_in_flight_request_timed_out() {
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                if (!request_in_flight_ || in_flight_timeout_reported_) {
                  return false;
                }
                in_flight_timeout_reported_ = true;
                if (!in_flight_result_obsolete_) {
                  in_flight_result_obsolete_ = true;
                  ++request_token_;
                }
                return true;
            } // End lock
        } // End func mark_in_flight_request_timed_out

        // Only clear the current request if the callback finishing now belongs //
        // to the request that is still active.                                 //
        void finish_in_flight_request(std::uint64_t token) {
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                if (
                    request_in_flight_ && in_flight_request_token_.has_value() &&
                    in_flight_request_token_.value() == token
                  )
                    clear_in_flight_request_locked();

            } // End lock
        } // End fnc finish_in_flight_request

        // Detach a timed-out planner request locally, then block new requests until  //
        // the planner service disappears and returns, indicating a restarted server. //
        bool detach_timed_out_request_for_restart_recovery() {

            // Local snapshot //
            std::optional<int64_t> request_id;
            std::optional<std::uint64_t> request_token;
            std::optional<PlanRequestReason> request_reason;
            std::optional<std::uint64_t> request_goal_generation;

            {
                std::lock_guard<std::mutex> lock(state_mutex_);

                // Only continue if there really is an outstanding request, it has timed out, and we know its ID and token. //
                if (
                    !request_in_flight_ || !in_flight_timeout_reported_ ||
                    !in_flight_request_id_.has_value() || !in_flight_request_token_.has_value()
                   )
                    return false;

                request_id = in_flight_request_id_;
                request_token = in_flight_request_token_;
                request_reason = in_flight_request_reason_;
                request_goal_generation = in_flight_goal_generation_;
            } // End lock

            // rclcpp::Client::remove_pending_request() only removes local response     //
            // bookkeeping. It does not cancel the already-dispatched service callback. //
            // Therefore a successful removal is paired with a mandatory server-restart //
            // gate below; otherwise a retry could overlap old planner work.            //
            if (!planner_client_->remove_pending_request(request_id.value()))
                return false;

            {
                std::lock_guard<std::mutex> lock(state_mutex_);

                // I was cleaning up old request 21, but the manager is now tracking request 22. Leave request 22 alone. //
                if (
                    !request_in_flight_ || !in_flight_request_token_.has_value() ||
                    in_flight_request_token_.value() != request_token.value()
                   )
                    return false;

                planner_restart_origin_reason_ = request_reason;
                planner_restart_origin_goal_generation_ = request_goal_generation;
                clear_in_flight_request_locked();
                planner_restart_required_ = true;
                planner_restart_unavailable_seen_ = false;
                last_request_ros_time_.reset();
            } // End lock

            return true;
        } // End func detach_timed_out_request_for_restart_recovery

        // Wait — this was only an optional periodic refresh. The robot is now almost at the goal, its existing //
        // same-goal path is still valid, and that path is clear on the newest grid. Don't stop the robot just  //
        // because this optional refresh timed out.                                                             //
        bool periodic_request_can_be_abandoned_in_terminal_region(double* robot_goal_distance = nullptr) {

            // This helper only applies when periodic replanning is enabled and    //
            // terminal-approach suppression is allowed. Otherwise, do not abandon //
            // the current periodic planner request                                //
            if (!terminal_approach_periodic_replan_suppression_enabled_ ||
                !periodic_replanning_enabled()
               )
                return false;

            // Local snapshot //
            geometry_msgs::msg::PoseStamped goal;
            bool active_plan_valid = false;
            bool same_goal_generation = false;

            {
                std::lock_guard<std::mutex> lock(state_mutex_);

                if (!have_goal_)
                    return false;

                goal = active_goal_;
                active_plan_valid = active_plan_valid_;

                // Goal did not changed for this plan //
                same_goal_generation =
                    active_plan_goal_generation_.has_value() &&
                    active_plan_goal_generation_.value() == goal_generation_;
            } // End lock

            if (!active_plan_valid || !same_goal_generation)
                return false;
                
            // Terminal timeout retention is allowed only with fresh planning/safety inputs. //
            const ReadinessResult readiness = planning_inputs_ready();
            if (!readiness.ready)
                return false;
    
            // Get robot pose //
            std::string robot_pose_failure;
            const std::optional<RobotPose2D> robot_pose = lookup_fresh_robot_pose(robot_pose_failure);
            if (!robot_pose.has_value())
                return false;

            const double distance = std::hypot(
              robot_pose->x - goal.pose.position.x,
              robot_pose->y - goal.pose.position.y);

            if (robot_goal_distance != nullptr)
                *robot_goal_distance = distance;

            // Invalid distance //
            if (!std::isfinite(distance) || distance > terminal_approach_distance_)
                return false;

            // A periodic request is optional once the robot has reached the terminal   //
            // region, but only while the currently executing same-goal path is freshly //
            // proven collision-free against the latest authoritative grid              //
            return validate_remaining_active_path_on_latest_grid().safety == ActivePathSafety::SAFE;

        } // End func periodic_request_can_be_abandoned_in_terminal_region

        // Measure and report the actual manager callback frequency. //
        void report_manager_tick_rate() {

            const std::chrono::steady_clock::time_point tick_now = std::chrono::steady_clock::now();

            if (last_manager_tick_steady_time_.has_value()) {

                const double elapsed =
                    std::chrono::duration<double>(
                        tick_now - last_manager_tick_steady_time_.value()
                    ).count();

                if (std::isfinite(elapsed) && elapsed > 0.0) {

                    const double actual_hz = 1.0 / elapsed;
        
                    RCLCPP_INFO_THROTTLE(
                        get_logger(), *get_clock(), 2000,
                        "Manager tick: %.2f Hz (%.3f s).",
                        actual_hz,
                        elapsed
                    );
                }
            }

            last_manager_tick_steady_time_ = tick_now;
        }

        //////////////////////
        // Planning helpers //
        //////////////////////

        //////////////////////////
        // Path Collision Logic //
        //////////////////////////

        // Build for the collision grid pre-computed vars //
        std::optional<GridCollisionContext> make_grid_collision_context(
            const nav_msgs::msg::OccupancyGrid & grid) const{

            const double resolution = static_cast<double>(grid.info.resolution);

            if (!std::isfinite(resolution) || resolution <= 0.0 ||
                grid.info.width == 0 || grid.info.height == 0)
                return std::nullopt;

            const std::size_t width = static_cast<std::size_t>(grid.info.width);
            const std::size_t height = static_cast<std::size_t>(grid.info.height);

            if (height != 0 && width > std::numeric_limits<std::size_t>::max() / height)
              return std::nullopt;

            if (grid.data.size() != width * height)
              return std::nullopt;

            // Require the OccupancyGrid origin to be planar with the map frame //
            const auto grid_origin_yaw = navigation_demo::math::planar_quaternion_yaw(grid.info.origin.orientation);

            if (!grid_origin_yaw.has_value() ||
                  (!std::isfinite(grid.info.origin.position.x) ||
                   !std::isfinite(grid.info.origin.position.y)
                  )
               )
                return std::nullopt;

            const double origin_yaw = grid_origin_yaw.value();
            // Furthest part of the cell from the center is one of the corners //
            const double half_cell_diagonal = 0.5 * std::sqrt(2.0) * resolution;

            // Wrap footprint into a radius //
            const double circumscribed_radius = std::max(
              std::hypot(collision_footprint_front_, collision_footprint_half_width_),
              std::hypot(collision_footprint_rear_, collision_footprint_half_width_));

            GridCollisionContext context;

            context.grid = &grid;
            context.resolution = resolution;

            context.origin_x = grid.info.origin.position.x;
            context.origin_y = grid.info.origin.position.y;
            context.origin_yaw = origin_yaw;

            context.cos_origin = std::cos(origin_yaw);
            context.sin_origin = std::sin(origin_yaw);

            context.search_radius = circumscribed_radius + half_cell_diagonal;
            context.front = collision_footprint_front_ + half_cell_diagonal;
            context.rear = collision_footprint_rear_ + half_cell_diagonal;
            context.half_width = collision_footprint_half_width_ + half_cell_diagonal;

            return context;
        } // End make_grid_collision_context

        // At a robot pose is footprint collision free //
        GridPathCheckResult footprint_check_on_grid(
            const GridCollisionContext & context,
            double robot_x,
            double robot_y,
            double robot_yaw) const {

            if (context.grid == nullptr)
                return GridPathCheckResult::INVALID_GRID;

            if (!std::isfinite(robot_x) || !std::isfinite(robot_y) || !std::isfinite(robot_yaw))
                return GridPathCheckResult::INVALID_PATH_GEOMETRY;

            const nav_msgs::msg::OccupancyGrid & grid = *context.grid;

            // Robot to grid coords //
            // In meters for now    //
            const double dx_origin = robot_x - context.origin_x;
            const double dy_origin = robot_y - context.origin_y;

            const double robot_center_grid_x = context.cos_origin * dx_origin + context.sin_origin * dy_origin;
            const double robot_center_grid_y = -context.sin_origin * dx_origin + context.cos_origin * dy_origin;

            // Find cells to inspect //
            const long long minimum_x = static_cast<long long>(std::floor((robot_center_grid_x - context.search_radius) / context.resolution));
            const long long maximum_x = static_cast<long long>(std::floor((robot_center_grid_x + context.search_radius) / context.resolution));
            const long long minimum_y = static_cast<long long>(std::floor((robot_center_grid_y - context.search_radius) / context.resolution));
            const long long maximum_y = static_cast<long long>(std::floor((robot_center_grid_y + context.search_radius) / context.resolution));

            // Out-of-bounds //
            if (
                minimum_x < 0 || minimum_y < 0 ||
                maximum_x >= static_cast<long long>(grid.info.width) ||
                maximum_y >= static_cast<long long>(grid.info.height)
               )
                return GridPathCheckResult::OUT_OF_BOUNDS;

            // Yaw robot in grid //
            const double robot_yaw_in_grid = robot_yaw - context.origin_yaw;

            // Often used //
            const double cos_robot_in_grid = std::cos(robot_yaw_in_grid);
            const double sin_robot_in_grid = std::sin(robot_yaw_in_grid);

            for (long long gy = minimum_y; gy <= maximum_y; ++gy) {
              const double cell_grid_y = (static_cast<double>(gy) + 0.5) * context.resolution; // Center y

              // How far this cell center y is from the robot center in y //
              const double cell_dy = cell_grid_y - robot_center_grid_y;

              for (long long gx = minimum_x; gx <= maximum_x; ++gx) {
                const double cell_grid_x = (static_cast<double>(gx) + 0.5) * context.resolution; // Center x

                // How far this cell center x is from the robot center in x //
                const double cell_dx = cell_grid_x - robot_center_grid_x;

                // Cells dx, dy to robot coordinates //
                const double robot_local_x = cos_robot_in_grid * cell_dx + sin_robot_in_grid * cell_dy;
                const double robot_local_y = -sin_robot_in_grid * cell_dx + cos_robot_in_grid * cell_dy;

                // Cell outside the robot footprint //
                if (robot_local_x < -context.rear || robot_local_x > context.front ||
                    std::abs(robot_local_y) > context.half_width)
                    continue;

                // Find index data //
                const std::size_t index = static_cast<std::size_t>(gy) * static_cast<std::size_t>(grid.info.width) +
                                          static_cast<std::size_t>(gx);
                if (index >= grid.data.size())
                    return GridPathCheckResult::INVALID_GRID;

                const int occupancy = static_cast<int>(grid.data[index]);

                // Unknown cell (-1). Keep the legacy fail-closed behavior by
                // default, but allow deployments to explicitly permit unknown.
                if (occupancy < 0) {
                    if (grid_unknown_is_obstacle_) {
                        RCLCPP_WARN(
                            get_logger(),
                            "GRID COLLISION: unknown cell treated as obstacle "
                            "cell=(%lld,%lld) cell_grid=(%.3f, %.3f) "
                            "robot=(%.3f, %.3f, yaw=%.3f) "
                            "cell_in_robot=(%.3f, %.3f) "
                            "footprint=[-%.3f,+%.3f] x +/-%.3f",
                            gx, gy,
                            cell_grid_x, cell_grid_y,
                            robot_x, robot_y, robot_yaw,
                            robot_local_x, robot_local_y,
                            context.rear,
                            context.front,
                            context.half_width
                        );

                        return GridPathCheckResult::COLLISION;
                    }

                    // Unknown is explicitly allowed by configuration.
                    continue;
                }

                // Known occupied cell.
                if (occupancy >= grid_collision_occupancy_threshold_) {
                    RCLCPP_WARN(
                        get_logger(),
                        "GRID COLLISION: occ=%d threshold=%d "
                        "cell=(%lld,%lld) cell_grid=(%.3f, %.3f) "
                        "robot=(%.3f, %.3f, yaw=%.3f) "
                        "cell_in_robot=(%.3f, %.3f) "
                        "footprint=[-%.3f,+%.3f] x +/-%.3f",
                        occupancy,
                        grid_collision_occupancy_threshold_,
                        gx, gy,
                        cell_grid_x, cell_grid_y,
                        robot_x, robot_y, robot_yaw,
                        robot_local_x, robot_local_y,
                        context.rear,
                        context.front,
                        context.half_width
                    );

                    return GridPathCheckResult::COLLISION;
                }
              } // End for x

            } // End for y

            return GridPathCheckResult::CLEAR;
        } // End of footprint_check_on_grid

        // Check the complete footprint sweep of an in-place rotation. The robot center //
        // stays fixed while yaw moves along the same shortest angular change used by   //
        // the path/controller geometry. Every intermediate orientation must be clear.  //
        GridPathCheckResult rotation_sweep_check_on_grid(
            const GridCollisionContext& context,
            double robot_x,
            double robot_y,
            double start_yaw,
            double target_yaw) const {

            if (
                !std::isfinite(robot_x) || !std::isfinite(robot_y) ||
                !std::isfinite(start_yaw) || !std::isfinite(target_yaw))
                return GridPathCheckResult::INVALID_PATH_GEOMETRY;

            const double yaw_delta =
                navigation_demo::math::shortest_angular_difference(
                    start_yaw,
                    target_yaw
                );

            if (!std::isfinite(yaw_delta))
                return GridPathCheckResult::INVALID_PATH_GEOMETRY;

            // Sample densely enough that a footprint corner cannot skip across an //
            // obstacle during a large in-place rotation.                          //
            const int angular_samples = static_cast<int>(
                std::ceil(
                    std::abs(yaw_delta) /
                    collision_check_max_rotation_step_
                )
            );

            const int samples = std::max(1, angular_samples);

            for (int sample = 0; sample <= samples; ++sample) {

                const double fraction =
                    static_cast<double>(sample) /
                    static_cast<double>(samples);

                const double yaw =
                    start_yaw + fraction * yaw_delta;

                const GridPathCheckResult footprint_result =
                    footprint_check_on_grid(
                        context,
                        robot_x,
                        robot_y,
                        yaw
                    );

                if (footprint_result != GridPathCheckResult::CLEAR)
                    return footprint_result;
            }

            return GridPathCheckResult::CLEAR;
        } // End of rotation_sweep_check_on_grid


        GridPathCheckResult path_check_on_grid(
            const nav_msgs::msg::Path& path,
            double minimum_s,
            const nav_msgs::msg::OccupancyGrid& grid) {

            if (path.poses.empty() || !std::isfinite(minimum_s) || minimum_s < 0.0)
                return GridPathCheckResult::INVALID_PATH_GEOMETRY;

            // Build re-used vars //
            const std::optional<GridCollisionContext> collision_context = make_grid_collision_context(grid);
            if (!collision_context.has_value())
                return GridPathCheckResult::INVALID_GRID;

            const GridCollisionContext& context = collision_context.value();

            // A one-pose goal-only plan requires the current robot x/y/yaw to check the //
            // actual in-place rotation sweep. The active-path wrapper handles that case. //
            if (path.poses.size() == 1)
                return GridPathCheckResult::INVALID_PATH_GEOMETRY;

            double segment_start_s = 0.0; // Distance along the path

            // Collision check for every segment //
            for (std::size_t index = 0; index + 1 < path.poses.size(); ++index) {
                const geometry_msgs::msg::Pose& first = path.poses[index].pose;
                const geometry_msgs::msg::Pose& second = path.poses[index + 1].pose;

                const std::optional<double> first_yaw = navigation_demo::math::planar_quaternion_yaw(first.orientation);
                const std::optional<double> second_yaw = navigation_demo::math::planar_quaternion_yaw(second.orientation);

                // Orientation invalid - fail //
                if (!first_yaw.has_value() || !second_yaw.has_value())
                    return GridPathCheckResult::INVALID_PATH_GEOMETRY;

                // Segment length //
                const double dx = second.position.x - first.position.x;
                const double dy = second.position.y - first.position.y;
                const double segment_length = std::hypot(dx, dy);

                // Bad geometry //
                if (!std::isfinite(segment_length))
                    return GridPathCheckResult::INVALID_PATH_GEOMETRY;

                // Skip before //
                const double segment_end_s = segment_start_s + segment_length;
                if (segment_end_s + 1.0e-12 < minimum_s) {
                    segment_start_s = segment_end_s;
                    continue;
                }

                const double yaw_delta = navigation_demo::math::shortest_angular_difference(first_yaw.value(), second_yaw.value());
                
                // In-place rotation between two path poses. Translation is zero, so sweep //
                // the footprint through every intermediate yaw at this fixed position.    //
                if (segment_length <= 1.0e-12) {

                    const GridPathCheckResult rotation_result =
                        rotation_sweep_check_on_grid(
                            context,
                            first.position.x,
                            first.position.y,
                            first_yaw.value(),
                            second_yaw.value()
                        );

                    if (rotation_result != GridPathCheckResult::CLEAR)
                        return rotation_result;

                    segment_start_s = segment_end_s;
                    continue;
                }

                // Normalize //
                const double start_t = std::clamp((minimum_s - segment_start_s) / segment_length, 0.0, 1.0);

                // How much to check //
                const double remaining_length = (1.0 - start_t) * segment_length;
                const double remaining_yaw_delta = (1.0 - start_t) * yaw_delta;

                // How many samples to use //
                const int linear_samples = static_cast<int>(std::ceil(remaining_length / collision_check_max_translation_step_));
                const int angular_samples = static_cast<int>(std::ceil(std::abs(remaining_yaw_delta) / collision_check_max_rotation_step_));

                const int samples = std::max({1, linear_samples, angular_samples});

                // Beginning + end-points -> "<=" //
                for (int sample = 0; sample <= samples; ++sample) {
                    const double fraction = static_cast<double>(sample) / static_cast<double>(samples);
                    const double t = start_t + (1.0 - start_t) * fraction;

                    const double x = first.position.x + t * dx;
                    const double y = first.position.y + t * dy;
                    const double yaw = first_yaw.value() + t * yaw_delta;

                    const GridPathCheckResult footprint_result =
                        footprint_check_on_grid(context, x, y, yaw);
                    if (footprint_result != GridPathCheckResult::CLEAR)
                        return footprint_result;
                } // End for for current segment

                segment_start_s = segment_end_s;
            } // End for collision checks per each segment

            return GridPathCheckResult::CLEAR;
        } // End of path_check_on_grid

        // Project onto only the plausible neighborhood of previously accepted path //
        // progress. This prevents a self-intersection or nearby later branch from making //
        // closest-point projection jump arbitrarily far ahead along the active path.      //
        PathProjection project_active_path_with_progress_window(
            const nav_msgs::msg::Path& path,
            double point_x,
            double point_y,
            const std::optional<double>& previous_progress_s) const {

            if (!active_path_progress_tracking_enabled_ || path.poses.size() <= 1) {
                return project_point_to_polyline(
                    path,
                    point_x,
                    point_y
                );
            }

            // Every executable normal plan should initialize progress at admission. If it //
            // is missing, fail closed instead of falling back to unrestricted projection. //
            if (
                !previous_progress_s.has_value() ||
                !std::isfinite(previous_progress_s.value()) ||
                previous_progress_s.value() < 0.0)
            {
                return PathProjection{};
            }

            const double minimum_projection_s = std::max(
                0.0,
                previous_progress_s.value() -
                active_path_progress_backward_tolerance_m_
            );

            const double maximum_projection_s =
                previous_progress_s.value() +
                active_path_progress_max_forward_jump_m_;

            return project_point_to_polyline(
                path,
                point_x,
                point_y,
                minimum_projection_s,
                maximum_projection_s
            );
        }

        // Basic collision wrapper //
        ActivePathValidationResult validate_remaining_active_path_on_latest_grid() {

            // Grid check not available //
            if (!enable_grid_path_collision_check_ || !require_grid_map_)
                return {ActivePathSafety::UNKNOWN, ActivePathValidationCode::CHECK_DISABLED};

            // Form a new snapshot //
            nav_msgs::msg::Path active_path;
            nav_msgs::msg::OccupancyGrid::SharedPtr latest_grid;
            std::optional<std::uint64_t> active_plan_id;
            std::optional<double> active_plan_progress_s;
            std::uint64_t grid_revision = 0;
            std::uint64_t goal_generation = 0;
            bool same_goal_generation = false;
            
            {
                std::lock_guard<std::mutex> lock(state_mutex_);

                if (!have_goal_ || !active_plan_valid_ || !active_plan_id_.has_value() ||
                    active_plan_path_.poses.empty())
                    return {ActivePathSafety::UNKNOWN, ActivePathValidationCode::NO_ACTIVE_PLAN};

                // Snapshot the current mission-goal generation first. The active plan must //
                // belong to this exact goal generation before we validate it further.      //
                goal_generation = goal_generation_;

                same_goal_generation = active_plan_goal_generation_.has_value() &&
                                       active_plan_goal_generation_.value() == goal_generation;

                if (!same_goal_generation)
                    return {
                        ActivePathSafety::UNKNOWN,
                        ActivePathValidationCode::GOAL_GENERATION_MISMATCH
                    };

                if (!latest_grid_map_)
                    return {ActivePathSafety::UNKNOWN, ActivePathValidationCode::GRID_UNAVAILABLE};

                active_path = active_plan_path_;
                latest_grid = latest_grid_map_;
                active_plan_id = active_plan_id_;
                active_plan_progress_s = active_plan_progress_s_;
                grid_revision = latest_grid_revision_;
            } // End lock 

            // Get current pose //
            std::string robot_pose_failure;
            const std::optional<RobotPose2D> robot_pose = lookup_fresh_robot_pose(robot_pose_failure);
            if (!robot_pose.has_value())
                return {ActivePathSafety::UNKNOWN, ActivePathValidationCode::ROBOT_POSE_UNAVAILABLE};

            // Project robot only within a plausible window around previously accepted //
            // progress. For a normal path, missing progress is a fail-closed condition  //
            // when progress tracking is enabled; never silently fall back to a whole-path //
            // nearest-point search that could jump across a self-intersection.          //
            if (
                active_path_progress_tracking_enabled_ &&
                active_path.poses.size() > 1 &&
                (
                    !active_plan_progress_s.has_value() ||
                    !std::isfinite(active_plan_progress_s.value()) ||
                    active_plan_progress_s.value() < 0.0
                )
               )
            {
                return {
                    ActivePathSafety::UNKNOWN,
                    ActivePathValidationCode::PROGRESS_UNAVAILABLE
                };
            }

            const PathProjection projection =
                project_active_path_with_progress_window(
                    active_path,
                    robot_pose->x,
                    robot_pose->y,
                    active_plan_progress_s
                );

            if (!projection.valid || !std::isfinite(projection.distance))
                return {ActivePathSafety::UNKNOWN, ActivePathValidationCode::PROJECTION_INVALID};

            // Continued execution must remain geometrically associated with the accepted path. //
            if (projection.distance > plan_admission_max_path_deviation_)
                return {ActivePathSafety::UNKNOWN, ActivePathValidationCode::PATH_DEVIATION_TOO_LARGE};

            GridPathCheckResult path_check =
                GridPathCheckResult::INVALID_PATH_GEOMETRY;


            // A one-pose plan means translation is already complete. The controller will  //
            // stay at the robot's CURRENT x/y and rotate toward the goal yaw, so validate //
            // that actual rotation sweep rather than checking only the footprint centered //
            // at the goal position.                                                       //
            if (active_path.poses.size() == 1) {

                // For goal-only execution the robot must remain inside the stricter goal //
                // position tolerance. A normal path-deviation tolerance is too loose here. //
                if (projection.distance > goal_only_position_tolerance_) {
                    return {
                        ActivePathSafety::UNKNOWN,
                        ActivePathValidationCode::PATH_DEVIATION_TOO_LARGE
                    };
                }

                const geometry_msgs::msg::Pose& target_pose =
                    active_path.poses.front().pose;

                const std::optional<double> target_yaw =
                    navigation_demo::math::planar_quaternion_yaw(
                        target_pose.orientation
                    );

                if (!target_yaw.has_value()) {
                    return {
                        ActivePathSafety::UNKNOWN,
                        ActivePathValidationCode::INVALID_PATH_GEOMETRY
                    };
                }

                const std::optional<GridCollisionContext> collision_context =
                    make_grid_collision_context(*latest_grid);

                if (!collision_context.has_value()) {
                    return {
                        ActivePathSafety::UNKNOWN,
                        ActivePathValidationCode::INVALID_GRID
                    };
                }

                // The goal-only controller must not translate. Rotation therefore occurs //
                // around the current robot center, not around the exact goal coordinates. //
                path_check = rotation_sweep_check_on_grid(
                                collision_context.value(),
                                robot_pose->x,
                                robot_pose->y,
                                robot_pose->yaw,
                                target_yaw.value()
                            );
            }

            // Normal multi-pose path: the robot may translate and rotate along the //
            // remaining path, so use the regular sampled path collision checker.   //
            else {

                if (projection.distance > plan_admission_max_path_deviation_) {
                    return {
                        ActivePathSafety::UNKNOWN,
                        ActivePathValidationCode::PATH_DEVIATION_TOO_LARGE
                    };
                }

                path_check = path_check_on_grid(
                                active_path,
                                projection.s,
                                *latest_grid
                            );
            }

            // The path check completed on a valid snapshot, but newer plan/grid state arrived //
            // before the result could be committed. Discard this stale validation result.     //
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                if (
                    !active_plan_valid_ || goal_generation_ != goal_generation ||
                    active_plan_id_ != active_plan_id || latest_grid_map_ != latest_grid ||
                    latest_grid_revision_ != grid_revision)
                    return {ActivePathSafety::UNKNOWN, ActivePathValidationCode::SNAPSHOT_SUPERSEDED};

                // Advance manager-side progress only after the exact plan/grid snapshot //
                // remains current and the remaining footprint sweep is CLEAR. Allow the //
                // projection itself to move slightly backward for localization noise,   //
                // but never decrease committed progress.                                //
                if (
                    path_check == GridPathCheckResult::CLEAR &&
                    active_path_progress_tracking_enabled_ &&
                    active_path.poses.size() > 1)
                {
                    if (!active_plan_progress_s_.has_value()) {
                        return {
                            ActivePathSafety::UNKNOWN,
                            ActivePathValidationCode::PROGRESS_UNAVAILABLE
                        };
                    }

                    active_plan_progress_s_ = std::max(
                        active_plan_progress_s_.value(),
                        projection.s
                    );
                }
            } // End lock

            ActivePathValidationResult result;
            result.path_deviation = projection.distance;
            result.remaining_path_length = std::max(0.0, projection.path_length - projection.s);
            result.validated_grid = latest_grid;
            result.validated_plan_id = active_plan_id;
            result.validated_grid_revision = grid_revision;

            if (path_check == GridPathCheckResult::CLEAR) {
                result.safety = ActivePathSafety::SAFE;
                result.code = ActivePathValidationCode::NONE;
            }
            else if (path_check == GridPathCheckResult::COLLISION) {
                result.safety = ActivePathSafety::BLOCKED;
                result.code = ActivePathValidationCode::COLLISION_DETECTED;
            }
            else {
                result.safety = ActivePathSafety::UNKNOWN;
                if (path_check == GridPathCheckResult::OUT_OF_BOUNDS)
                    result.code = ActivePathValidationCode::OUT_OF_BOUNDS;
                else if (path_check == GridPathCheckResult::INVALID_GRID)
                    result.code = ActivePathValidationCode::INVALID_GRID;
                else
                    result.code = ActivePathValidationCode::INVALID_PATH_GEOMETRY;
            }

            return result;
        } // End of func validate_remaining_active_path_on_latest_grid

        // Does the last point of manager matches with the last of the path //
        PlanValidationResult validate_plan_endpoint(const geometry_msgs::msg::Pose & endpoint_pose) {
            const auto endpoint_geometry_error = pose_geometry_error(endpoint_pose);
            if (endpoint_geometry_error.has_value()) {
                return {
                    false,
                    "PLAN_REJECTED_INVALID_ENDPOINT",
                    std::string("the final waypoint has invalid pose geometry: ") +
                    endpoint_geometry_error.value()
                };
            } // Generic checks

            const auto endpoint_yaw = navigation_demo::math::planar_quaternion_yaw(endpoint_pose.orientation);
            if (!endpoint_yaw.has_value()) {
                return {
                    false,
                    "PLAN_REJECTED_INVALID_ENDPOINT",
                    "the final waypoint must have a finite position and valid quaternion"
                };
            } // Yaw

            geometry_msgs::msg::PoseStamped active_goal;
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                if (!have_goal_) {
                    return {
                        false,
                        "PLAN_REJECTED_NO_ACTIVE_GOAL",
                        "there is no active mission goal for endpoint validation"
                    };
                }
              active_goal = active_goal_;
            } // Lock

            const auto active_goal_yaw = navigation_demo::math::planar_quaternion_yaw(active_goal.pose.orientation);
            if (pose_geometry_error(active_goal.pose).has_value() || !active_goal_yaw.has_value()) {
                return {
                    false,
                    "PLAN_REJECTED_INVALID_ACTIVE_GOAL",
                    "the active mission goal is not a finite planar pose"
                };
            } // Planarity

            const double goal_position_error = std::hypot(endpoint_pose.position.x - active_goal.pose.position.x,
                                                          endpoint_pose.position.y - active_goal.pose.position.y);
            const double goal_height_error = std::abs(endpoint_pose.position.z - active_goal.pose.position.z);
            const double goal_yaw_error = navigation_demo::math::absolute_angular_difference(endpoint_yaw.value(), active_goal_yaw.value());

            if (
                goal_position_error > plan_goal_match_position_tolerance_ ||
                goal_height_error > plan_goal_match_position_tolerance_ ||
                goal_yaw_error > plan_goal_match_yaw_tolerance_) {

                return {
                    false,
                    "PLAN_REJECTED_GOAL_MISMATCH",
                    "the final waypoint does not match the active mission goal",
                    goal_position_error,
                    goal_height_error,
                    goal_yaw_error
                };
            } // Goal is different

            return {true, "VALID", "", goal_position_error, goal_height_error, goal_yaw_error};
        } // End of func validate_plan_endpoint

        // Can we safely execute a one-waypoint / goal-only plan? //
        PlanValidationResult validate_goal_only_plan(
            const geometry_msgs::msg::Pose& waypoint_pose) {

            if (!allow_goal_only_plan_) {
                return {
                    false,
                    "PLAN_REJECTED_GOAL_ONLY_DISABLED",
                    "one-waypoint plans are disabled by allow_goal_only_plan"
                };
            }

            // Goal-only execution may rotate the full footprint in place, so the     //
            // authoritative occupancy-grid collision check must be available before //
            // exposing this one-pose plan to the controller.                         //
            if (!require_grid_map_ || !enable_grid_path_collision_check_) {
                return {
                    false,
                    "PLAN_REJECTED_GOAL_ONLY_COLLISION_CHECK_UNAVAILABLE",
                    "goal-only execution requires the manager occupancy-grid collision check"
                };
            }

            // Get target yaw first. //
            const std::optional<double> target_yaw =
                navigation_demo::math::planar_quaternion_yaw(
                    waypoint_pose.orientation
                );

            if (!target_yaw.has_value()) {
                return {
                    false,
                    "PLAN_REJECTED_GOAL_ONLY_INVALID_TARGET",
                    "the goal-only target does not contain a valid planar yaw"
                };
            }


            /////////////////////////
            // Snapshot latest grid //
            /////////////////////////

            nav_msgs::msg::OccupancyGrid::SharedPtr latest_grid;
            std::optional<rclcpp::Time> latest_grid_stamp;

            {
                std::lock_guard<std::mutex> lock(state_mutex_);

                latest_grid = latest_grid_map_;
                latest_grid_stamp = last_grid_map_ros_time_;
            }

            if (!latest_grid || !latest_grid_stamp.has_value()) {
                return {
                    false,
                    "PLAN_REJECTED_GOAL_ONLY_GRID_UNAVAILABLE",
                    "the authoritative occupancy grid is unavailable"
                };
            }

            // Goal-only admission must use fresh obstacle evidence. //
            if (grid_map_is_dynamic_) {

                const double grid_age =
                    (this->now() - latest_grid_stamp.value()).seconds();

                if (
                    !std::isfinite(grid_age) ||
                    grid_age < 0.0 ||
                    grid_age > grid_map_max_age_sec_)
                {
                    return {
                        false,
                        "PLAN_REJECTED_GOAL_ONLY_STALE_GRID",
                        "the authoritative occupancy grid is outside the configured freshness window"
                    };
                }
            }


            ////////////////////////
            // Current robot pose //
            ////////////////////////

            std::string robot_pose_failure;

            const std::optional<RobotPose2D> robot_pose =
                lookup_fresh_robot_pose(robot_pose_failure);

            if (!robot_pose.has_value()) {
                return {
                    false,
                    "PLAN_REJECTED_GOAL_ONLY_ROBOT_POSE_UNAVAILABLE",
                    std::string("the current robot pose is unavailable: ") +
                    robot_pose_failure
                };
            }


            ///////////////////////
            // Position admission //
            ///////////////////////

            const double robot_goal_distance =
                std::hypot(
                    robot_pose->x - waypoint_pose.position.x,
                    robot_pose->y - waypoint_pose.position.y
                );

            if (
                !std::isfinite(robot_goal_distance) ||
                robot_goal_distance > goal_only_position_tolerance_)
            {
                return {
                    false,
                    "PLAN_REJECTED_GOAL_ONLY_TOO_FAR",
                    "the robot is outside goal_only_position_tolerance; "
                    "a translational path is required"
                };
            }


            ////////////////////////////
            // Rotation sweep admission //
            ////////////////////////////

            const std::optional<GridCollisionContext> collision_context =
                make_grid_collision_context(*latest_grid);

            if (!collision_context.has_value()) {
                return {
                    false,
                    "PLAN_REJECTED_GOAL_ONLY_INVALID_GRID",
                    "the authoritative occupancy grid cannot be used for footprint collision checking"
                };
            }

            // Goal-only execution must not translate. Therefore check the footprint   //
            // rotating around the robot's CURRENT x/y from its CURRENT yaw all the way //
            // to the requested goal yaw before the one-pose plan is ever published.    //
            const GridPathCheckResult rotation_result =
                rotation_sweep_check_on_grid(
                    collision_context.value(),
                    robot_pose->x,
                    robot_pose->y,
                    robot_pose->yaw,
                    target_yaw.value()
                );


            // An obstacle intersects the required in-place rotation. Do not expose //
            // this one-pose plan to the controller. A translational planner path may //
            // still be able to reposition the robot and approach the goal safely.   //
            if (rotation_result == GridPathCheckResult::COLLISION) {
                return {
                    false,
                    "PLAN_REJECTED_GOAL_ONLY_ROTATION_BLOCKED",
                    "the required in-place rotation footprint sweep intersects a blocked occupancy-grid cell"
                };
            }

            // The complete rotating footprint must remain inside the authoritative grid. //
            if (rotation_result == GridPathCheckResult::OUT_OF_BOUNDS) {
                return {
                    false,
                    "PLAN_REJECTED_GOAL_ONLY_ROTATION_OUT_OF_BOUNDS",
                    "the required in-place rotation footprint leaves the authoritative grid"
                };
            }

            if (rotation_result == GridPathCheckResult::INVALID_GRID) {
                return {
                    false,
                    "PLAN_REJECTED_GOAL_ONLY_INVALID_GRID",
                    "the authoritative occupancy grid became invalid during goal-only admission"
                };
            }

            if (rotation_result == GridPathCheckResult::INVALID_PATH_GEOMETRY) {
                return {
                    false,
                    "PLAN_REJECTED_GOAL_ONLY_INVALID_ROTATION",
                    "the goal-only rotation sweep contains invalid geometry"
                };
            }


            // The first rotation sweep may take enough time for the physical base or   //
            // localization estimate to change. Re-read TF immediately before goal-only //
            // admission and confirm that translation is still complete.                //
            std::string final_robot_pose_failure;
            const std::optional<RobotPose2D> final_robot_pose =
                lookup_fresh_robot_pose(final_robot_pose_failure);

            if (!final_robot_pose.has_value()) {
                return {
                    false,
                    "PLAN_REJECTED_GOAL_ONLY_ROBOT_POSE_UNAVAILABLE",
                    std::string(
                        "the robot pose became unavailable before final goal-only admission: "
                    ) + final_robot_pose_failure
                };
            }

            const double final_robot_goal_distance =
                std::hypot(
                    final_robot_pose->x - waypoint_pose.position.x,
                    final_robot_pose->y - waypoint_pose.position.y
                );

            // Goal-only means translation is already complete. If the newest TF says the  //
            // robot is now outside the existing goal-only tolerance, do not publish a     //
            // one-pose target; the caller will fall back to a translational planner path.  //
            if (
                !std::isfinite(final_robot_goal_distance) ||
                final_robot_goal_distance > goal_only_position_tolerance_)
            {
                return {
                    false,
                    "PLAN_REJECTED_GOAL_ONLY_TOO_FAR",
                    "the robot moved outside goal_only_position_tolerance before final "
                    "goal-only admission; a translational path is required"
                };
            }

            // Re-run the short in-place sweep from the newest x/y/yaw so the collision  //
            // proof matches the maneuver that would actually be executed after publish. //
            const GridPathCheckResult final_rotation_result =
                rotation_sweep_check_on_grid(
                    collision_context.value(),
                    final_robot_pose->x,
                    final_robot_pose->y,
                    final_robot_pose->yaw,
                    target_yaw.value()
                );

            if (final_rotation_result == GridPathCheckResult::COLLISION) {
                return {
                    false,
                    "PLAN_REJECTED_GOAL_ONLY_ROTATION_BLOCKED",
                    "the final fresh-pose in-place rotation sweep intersects a blocked occupancy-grid cell"
                };
            }

            if (final_rotation_result == GridPathCheckResult::OUT_OF_BOUNDS) {
                return {
                    false,
                    "PLAN_REJECTED_GOAL_ONLY_ROTATION_OUT_OF_BOUNDS",
                    "the final fresh-pose in-place rotation sweep leaves the authoritative grid"
                };
            }

            if (final_rotation_result == GridPathCheckResult::INVALID_GRID) {
                return {
                    false,
                    "PLAN_REJECTED_GOAL_ONLY_INVALID_GRID",
                    "the authoritative occupancy grid is invalid during the final goal-only rotation check"
                };
            }

            if (final_rotation_result == GridPathCheckResult::INVALID_PATH_GEOMETRY) {
                return {
                    false,
                    "PLAN_REJECTED_GOAL_ONLY_INVALID_ROTATION",
                    "the final fresh-pose goal-only rotation sweep contains invalid geometry"
                };
            }

            // Position is still complete and the rotation sweep from the newest pose is //
            // clear. The one-pose plan may now be admitted.                             //
            return {
                true,
                "VALID",
                "",
                0.0,
                0.0,
                0.0
            };
        } // End of func validate_goal_only_plan

        // Core function for collision checks when a new grid exists //
        bool handle_active_path_grid_validation(){
            if (!grid_path_replanning_enabled_)
                return false;

            const std::chrono::steady_clock::time_point steady_now = std::chrono::steady_clock::now();
            std::uint64_t latest_revision = 0;
            {
                std::lock_guard<std::mutex> lock(state_mutex_);

                // Should we validate at all ? //
                if (
                    !have_goal_ || !active_plan_valid_ || !active_plan_id_.has_value() ||
                    active_plan_path_.poses.empty() || latest_grid_revision_ == 0
                   )
                    return false;

                latest_revision = latest_grid_revision_;

                // Did we check already for this plan and grid //
                if (
                    active_plan_validated_grid_revision_.has_value() &&
                    active_plan_validated_grid_revision_.value() >= latest_revision
                   )
                    return false;

                const double minimum_period_sec = 1.0 / grid_path_validation_rate_hz_;

                if (last_grid_path_validation_steady_time_.has_value()) {
                    const double elapsed = std::chrono::duration<double>(steady_now - last_grid_path_validation_steady_time_.value()).count();
                    
                    // Too soon //
                    if (std::isfinite(elapsed) && elapsed >= 0.0 && elapsed < minimum_period_sec)
                        return false;
                } // Timer exist

                // We are actually admitting a new validation now. //
                last_grid_path_validation_steady_time_ = steady_now;
               
            } // End lock

            // Run validation //
            const ActivePathValidationResult validation = validate_remaining_active_path_on_latest_grid();

            // The result became stale while I was calculating it //
            if (validation.code == ActivePathValidationCode::SNAPSHOT_SUPERSEDED) {
                RCLCPP_DEBUG(
                    get_logger(),
                    "Active-path grid validation was superseded by newer manager state; "
                    "checking the latest plan/grid pair on the next validation slot."
                );

              return false;
            }

            // Path is safe //
            if (validation.safety == ActivePathSafety::SAFE && validation.validated_grid_revision.has_value()) {
                bool committed = false;

                {
                    std::lock_guard<std::mutex> lock(state_mutex_);

                    // Still for the same plan //
                    if (
                      active_plan_valid_ && active_plan_id_ == validation.validated_plan_id &&
                      latest_grid_map_ == validation.validated_grid &&
                      latest_grid_revision_ == validation.validated_grid_revision.value())
                    {
                      active_plan_validated_grid_revision_ = validation.validated_grid_revision;
                      committed = true;
                    }
                } // End lock

                // Current ok //
                if (committed) {
                    RCLCPP_DEBUG(
                        get_logger(),
                        "Newest occupancy-grid revision %llu leaves the remaining active path "
                        "SAFE (deviation %.3f m, remaining %.3f m); keeping plan without planner.",
                        static_cast<unsigned long long>(validation.validated_grid_revision.value()),
                        validation.path_deviation, validation.remaining_path_length
                    );
                }

              return false;

            } // Path is safe
            else{ // Path is BLOCKED or UNKNOWN

                const char* failure_status = validation.safety == ActivePathSafety::BLOCKED ?
                                             "ACTIVE_PLAN_BLOCKED_LATEST_GRID" : "ACTIVE_PLAN_SAFETY_UNKNOWN_LATEST_GRID";
                const char* request_reason = validation.safety == ActivePathSafety::BLOCKED ?
                                             "ACTIVE_PATH_BLOCKED_LATEST_GRID" : "ACTIVE_PATH_SAFETY_UNKNOWN_LATEST_GRID";

                RCLCPP_WARN(
                    get_logger(),
                    "Latest authoritative occupancy grid makes the remaining active path %s (reason=%s). "
                    "Stopping the current plan and requesting planner against the latest inputs.",
                    validation.safety == ActivePathSafety::BLOCKED ? "BLOCKED" : "UNKNOWN",
                    active_path_validation_code_name(validation.code)
                );

                // Stop controller //
                handle_planning_failure(failure_status);
                
                // The active path was invalidated for safety. If no planner call already owns //
                // recovery, keep this goal immediately eligible for another planning attempt. //
                make_idle_goal_retry_eligible();

                bool request_in_flight = false;
                {
                    std::lock_guard<std::mutex> lock(state_mutex_);
                    request_in_flight = request_in_flight_;
                } // End lock

                // If we did not send a plan request already send one //
                if (!request_in_flight) {
                    request_plan(request_reason);
                }
                else {
                    RCLCPP_WARN(
                        get_logger(),
                        "The active path was invalidated while a planner request is already in flight; "
                        "keeping request serialization and waiting for that result instead of "
                        "starting overlapping planner work."
                    );
                }

                // Collision found //
                return true;

            } // End if path is BLOCKED or UNKNOWN
        } // End func handle_active_path_grid_validation


        //////////////////////////
        // Path Collision Logic //
        //////////////////////////


        ////////////////
        // Core logic //
        ////////////////

        void request_plan(const char* reason) {
            geometry_msgs::msg::PoseStamped goal;
            std::uint64_t request_goal_generation = 0;
            std::uint64_t token = 0;

            {
                std::lock_guard<std::mutex> lock(state_mutex_);

                // No goal, active request, restart recovery, or retry-limit terminal fault. //
                if (
                    !have_goal_ ||
                    request_in_flight_ ||
                    planner_restart_required_ ||
                    planning_retry_limit_reached_)
                {
                    return;
                }
              
                goal = active_goal_;
                request_goal_generation = goal_generation_;
            } // End lock

            // Data are unavailable - stop plan - inform the controller //
            const ReadinessResult readiness = planning_inputs_ready();
            if (!readiness.ready) {
                handle_planning_failure(readiness.status);
                
                // No service request has been started yet. Keep this unresolved goal //
                // immediately retryable when the required inputs become healthy.     //
                make_idle_goal_retry_eligible();
                
                return;
            }

            // Case A: once translation is already complete, do not ask the discretized   //
            // planner lattice for a zero-length path. Publish the exact mission goal as a //
            // guarded one-pose target and let the controller stop/align/dwell            //
            const GoalOnlyPrecheckResult goal_only_precheck = maybe_publish_direct_goal_only_plan(goal, reason);
            // A valid direct goal-only plan was already published. //
            if (goal_only_precheck == GoalOnlyPrecheckResult::PUBLISHED)
                return;

            // Goal-only admission failed without starting planner. Treat that as a   //
            // bounded planning attempt so a persistent failure cannot loop at 5 Hz. //
            if (goal_only_precheck == GoalOnlyPrecheckResult::FAILED) {
                schedule_bounded_planning_retry("GOAL_ONLY_PRECHECK_FAILED");
                return;
            }

            // Waiting for a planning service //
            if (!planner_client_->service_is_ready()) {
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 2000,
                    "Waiting for planner service '%s'.", planner_service_.c_str()
                );

                publish_status("WAITING_FOR_PLANNER");
                return;
            }

            // Create the request //
            std::shared_ptr<mrpt_nav_interfaces::srv::MakePlanTo::Request> request =
                                                               std::make_shared<mrpt_nav_interfaces::srv::MakePlanTo::Request>();
            request->target = goal;
            request->target.header.stamp = this->now();

            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                request_in_flight_ = true;
                in_flight_result_obsolete_ = false;
                in_flight_timeout_reported_ = false;
                in_flight_request_reason_ = classify_plan_request_reason(reason);
                in_flight_goal_generation_ = request_goal_generation;
                request_start_ros_time_ = this->now();
                last_request_ros_time_ = request_start_ros_time_;
                token = ++request_token_;
                in_flight_request_token_ = token;
            } // End lock

            publish_status(std::string("PLANNING_") + reason);

            // Actually send the request //
            try {

                // Send and do not block - use plan_response_callback to receive the message //
                const rclcpp::Client<mrpt_nav_interfaces::srv::MakePlanTo>::SharedFutureAndRequestId pending =
                                planner_client_->async_send_request(
                                    request,
                                    [this, token](rclcpp::Client<mrpt_nav_interfaces::srv::MakePlanTo>::SharedFuture future) {
                                        this->plan_response_callback(token, future);
                                    }
                                );

                // Save our request id //
                {
                    std::lock_guard<std::mutex> lock(state_mutex_);

                    // After async_send_request() returned, am I still tracking the exact request I just sent? //
                    if (
                       request_in_flight_ && in_flight_request_token_.has_value() &&
                       in_flight_request_token_.value() == token
                       )
                        in_flight_request_id_ = pending.request_id;

                    else {
                        RCLCPP_ERROR(
                            get_logger(),
                            "Lost bookkeeping for planner request %lld after send; refusing to "
                            "detach it because that could permit overlapping server work.",
                            static_cast<long long>(pending.request_id)
                        );
                    }
                } // End lock

            } // End try

            catch (const std::exception & ex) {
                bool current_request = false;

                {
                    std::lock_guard<std::mutex> lock(state_mutex_);
                    if (
                        request_in_flight_ && in_flight_request_token_.has_value() &&
                        in_flight_request_token_.value() == token){

                        // Is this failed send still the current valid request? //
                        current_request = !in_flight_result_obsolete_ && token == request_token_;

                        // Stop trackign the current request //
                        clear_in_flight_request_locked();
                        
                        // Invalidate the failed request token. Retry eligibility is decided //
                        // by the bounded retry policy after the request bookkeeping is clear. //
                        if (current_request) {
                            ++request_token_;
                        }
                        // Otherwise it was already obsolete; newer manager state owns what happens next. //
                    }
                } // End lock

                RCLCPP_ERROR_THROTTLE(
                    get_logger(), *get_clock(), 2000,
                    "Failed to send planner request: %s", ex.what()
                );

                // Cancel controller and use the bounded planner-failure retry policy. //
                if (current_request) {
                    handle_planning_failure("PLAN_SEND_ERROR");
                    schedule_bounded_planning_retry("PLAN_SEND_ERROR");
                }
            } // End catch

            // Request ok //

        } // End fun request_plan

        void plan_response_callback(std::uint64_t token, rclcpp::Client<mrpt_nav_interfaces::srv::MakePlanTo>::SharedFuture future){
            const rclcpp::Time callback_time = this->now(); // When response arrived

            std::optional<PlanRequestReason> response_request_reason; // Why made
            std::optional<std::uint64_t> response_goal_generation;      // Goal generation that created this request
            
            bool discard_obsolete_response = false; // Do not process 
            bool response_timed_out = false;        // Too late 
            bool request_was_timed_out = false;     // Already in timeout
            bool retry_after_discard = false;       // Replan if an active goal still exists
            bool response_belongs_to_current_goal = false;

            double response_age_sec = std::numeric_limits<double>::quiet_NaN();

            // Verify this callback still belongs to the tracked planner request,      //
            // then reject it if it became obsolete or exceeded the response timeout. //
            {
                std::lock_guard<std::mutex> lock(state_mutex_);

                // The old planner call is still running, but the manager has moved to newer //
                // state, so its eventual response must be discarded.                    //
                if (!request_in_flight_ || !in_flight_request_token_.has_value() ||
                    in_flight_request_token_.value() != token) {

                    RCLCPP_ERROR(
                        get_logger(),
                        "Received planner response for untracked request token=%llu. "
                        "No replacement request will be started from this callback.",
                        static_cast<unsigned long long>(token)
                    );
                    return;
                }

                response_request_reason = in_flight_request_reason_;
                response_goal_generation = in_flight_goal_generation_;
              
                // Only calculate whether this response timed out if it is still a current, //
                // non-obsolete request and we know when it started.                        //
                if (
                    !in_flight_result_obsolete_ && token == request_token_ &&
                    request_start_ros_time_.has_value()){


                    response_age_sec = (callback_time - request_start_ros_time_.value()).seconds();
                    // This request has timed out. //
                    if (
                        std::isfinite(response_age_sec) &&
                        response_age_sec > planner_response_timeout_sec_) {

                        // The service call has physically completed, but too late to be
                        // admissible. Mark the result obsolete before any future.get() or
                        // plan validation so this callback cannot reactivate motion.
                        in_flight_timeout_reported_ = true;
                        in_flight_result_obsolete_ = true;
                        ++request_token_;
                        response_timed_out = true;
                    } // end if Timeout
                }

                // “For any reason, has this result become unusable?” -> timeout or new goal arrived //
                if (in_flight_result_obsolete_ || token != request_token_) {

                    request_was_timed_out = in_flight_timeout_reported_;
                    retry_after_discard = have_goal_;
                    response_belongs_to_current_goal =
                        have_goal_ && response_goal_generation.has_value() &&
                        response_goal_generation.value() == goal_generation_;
                    
                    // Clear bookkeeping -> already locked //
                    clear_in_flight_request_locked();

                    discard_obsolete_response = true;
                }
            } // End lock

            // Stop here request is obsolete but we might follow the old path if we are close to the goal //
            if (discard_obsolete_response) {

                // Was this just a timed-out periodic refresh near the goal, where the old same-goal //
                // path is still safe enough to keep?                                                //
                bool retain_after_terminal_periodic_timeout = false;

                // A timed-out periodic refresh near the goal may be abandoned if the        //
                // current same-goal path is still safe, avoiding an unnecessary stop/retry. //
                if (
                    request_was_timed_out && retry_after_discard &&
                    response_belongs_to_current_goal &&
                    response_request_reason.has_value() &&
                    response_request_reason.value() == PlanRequestReason::PERIODIC) {

                    // Near goal and still safe? //
                    retain_after_terminal_periodic_timeout = periodic_request_can_be_abandoned_in_terminal_region();
                }

                // Timeout for waiting but with retry //
                if (request_was_timed_out && retry_after_discard) {

                    // This timeout belonged to an older goal generation. The current goal //
                    // must not lose one of its retries because old planner work drained late. //
                    if (!response_belongs_to_current_goal) {
                        RCLCPP_WARN(
                            get_logger(),
                            "Timed-out planner work from an older goal generation has drained. "
                            "The current goal retry budget is unchanged; planning the current goal now."
                        );
                    }

                    // Near goal //
                    else if (retain_after_terminal_periodic_timeout) {
                        RCLCPP_WARN(
                            get_logger(),
                            "Discarded a timed-out PERIODIC_REPLAN after the robot entered the "
                            "terminal region. The same-goal active path remains clear on the "
                            "latest grid, so the timeout does not invalidate it."
                        );

                        publish_status("PERIODIC_REPLAN_ABANDONED_TERMINAL_APPROACH");
                        retry_after_discard = false; // Do not send a new request
                    }

                    // Not near the goal //
                    else {
                        if (response_timed_out) {
                            RCLCPP_ERROR(
                                get_logger(),
                                "Rejected planner response received after %.3f s; the configured "
                                "end-to-end response timeout is %.3f s (token=%llu).",
                                response_age_sec, planner_response_timeout_sec_,
                                static_cast<unsigned long long>(token)
                            );
                        }

                        else {
                            RCLCPP_ERROR(
                                get_logger(),
                                "A previously timed-out planner request has now drained, but no safe "
                                "terminal periodic continuation is currently proven."
                            );
                        }

                        // Stop controller //
                        handle_planning_failure("PLAN_TIMEOUT");
                        
                        // This completed planner attempt timed out. Consume one bounded retry //
			// before allowing the current goal to issue another planner request. //
		        retry_after_discard = schedule_bounded_planning_retry("PLAN_TIMEOUT");
                    }
                }

                // Response arrived after the timeout, but no active goal remains, so just discard it. //
                else if (response_timed_out) {
                    RCLCPP_ERROR(
                        get_logger(),
                        "Rejected planner response received after %.3f s; the configured "
                        "end-to-end response timeout is %.3f s (token=%llu).",
                        response_age_sec, planner_response_timeout_sec_,
                        static_cast<unsigned long long>(token)
                    );
                }

                // Response became obsolete for a non-timeout reason, such as a new goal or cancel. //
                else {
                    RCLCPP_WARN(
                        get_logger(),
                        "Discarded obsolete planner response (token=%llu); the previous server "
                        "call has now actually completed.",
                        static_cast<unsigned long long>(token)
                    );
                }

                // The old call has finished; if a current goal still exists, request its plan now. //
                if (retry_after_discard)
                    request_plan("DEFERRED_REPLAN"); // This is non-blocking

                return;
            }  // Request is obsolete

            // Parse response //
            std::shared_ptr<mrpt_nav_interfaces::srv::MakePlanTo::Response> response;
            try {
                response = future.get();
            }
            catch (const std::exception & ex) {
                RCLCPP_ERROR(get_logger(), "planner service response failed: %s", ex.what());

                // Stop controller //
                handle_planning_failure("PLAN_SERVICE_ERROR");

                // Clear bookkeeping request failed - we lock inside //
                finish_in_flight_request(token);
                
                // Service failures are recoverable, but retries are bounded per goal. //
                schedule_bounded_planning_retry("PLAN_SERVICE_ERROR");
                return;
            }

            // Map or data not available //
            const ReadinessResult readiness = planning_inputs_ready();
            if (!readiness.ready) {
                RCLCPP_WARN(get_logger(), "Discarding planner response because required inputs became stale.");

                // Stop controller //
                handle_planning_failure(readiness.status);

                // Clear bookkeeping //
                finish_in_flight_request(token);
                
               // No accepted plan exists, so retry this current goal once inputs recover. //
                make_idle_goal_retry_eligible();
    
                return;
            }

            if (!response->valid_path_found) {
                double robot_goal_distance = std::numeric_limits<double>::quiet_NaN();

                const bool terminal_recovery_request =
                    response_request_reason.has_value() &&
                    response_request_reason.value() == PlanRequestReason::TERMINAL_RECOVERY;

                // Near-goal retention is useful for optimization/event replans while
                // the old route still has executable progress. It is NOT valid after
                // APP explicitly reports that the terminal path is exhausted and a
                // new translational recovery is required.
                if (
                    !terminal_recovery_request &&
                    can_retain_active_plan_after_near_goal_no_path(robot_goal_distance)
                ){
                    RCLCPP_WARN(
                        get_logger(),
                        "planner reported no valid path %.3f m from the goal. Retaining the "
                        "existing same-goal plan after revalidating its remaining corridor; "
                        "GOAL_ONLY will take over at %.3f m.",
                        robot_goal_distance, goal_only_position_tolerance_
                    );

                    publish_status("ACTIVE_PLAN_RETAINED_NEAR_GOAL");

                    // Clear bookkeeping //
                    finish_in_flight_request(token);

                    return;
                }

                // Not even close to the goal //
                else{

                    RCLCPP_ERROR(
                        get_logger(),
                        "planner reported no valid path and no bounded usable same-goal plan is "
                        "available; stopping and reporting planning failure."
                    );


                    // We can retry later but not immediately //
                    // Stop controller and stop bookkeeping   //
                    invalidate_active_plan("PLANNING_FAILED_NO_VALID_PATH", true);
                    finish_in_flight_request(token);
                    schedule_bounded_planning_retry("PLANNING_FAILED_NO_VALID_PATH");
            
                    return;
                }
            } // No path valid was found in the response

            // Incorrect frame //
            if (response->waypoints.header.frame_id != global_frame_) {
                RCLCPP_ERROR(
                    get_logger(), "Rejected planner result in frame '%s'; expected '%s'.",
                    response->waypoints.header.frame_id.c_str(), global_frame_.c_str()
                 );

                // We can retry later but not immediately //
                // Stop controller and stop bookkeeping   //
                handle_planning_failure("PLAN_REJECTED_WRONG_FRAME");
                finish_in_flight_request(token);
                schedule_bounded_planning_retry("PLAN_REJECTED_WRONG_FRAME");

                return;
            }

            const std::size_t waypoint_count = response->waypoints.waypoints.size();
            const bool goal_only_plan = waypoint_count == 1;

            // minimum_path_poses refers to the path that will actually reach the       //
            // controller. When exact-goal stripping is enabled, the final planner-added  //
            // pose is validation metadata rather than executable path geometry.       //
            const bool will_remove_appended_exact_goal =
                !goal_only_plan &&
                remove_appended_exact_goal_ &&
                waypoint_count > 0;
            const std::size_t executable_waypoint_count =
                waypoint_count - (will_remove_appended_exact_goal ? 1U : 0U);

            // Not enough waypoints //
            if (
                !goal_only_plan &&
                executable_waypoint_count < static_cast<std::size_t>(minimum_path_poses_)) {
                RCLCPP_ERROR(
                    get_logger(),
                    "Rejected planner result with %zu returned waypoints but only %zu "
                    "executable waypoints after configured exact-goal handling; need at "
                    "least %d executable waypoints.",
                    waypoint_count, executable_waypoint_count, minimum_path_poses_
                );

                // We can retry later but not immediately //
                // Stop controller and stop bookkeeping   //
                handle_planning_failure("PLAN_REJECTED_TOO_SHORT");
                finish_in_flight_request(token);
                schedule_bounded_planning_retry("PLAN_REJECTED_TOO_SHORT");
              
                return;
            }


            // Validate points and later final point //

            for (std::size_t index = 0; index + 1 < waypoint_count; ++index) {

                // Current point check //
                const std::optional<std::string> waypoint_geometry_error = pose_geometry_error(response->waypoints.waypoints[index].target);
                if (waypoint_geometry_error.has_value()) {
                    RCLCPP_ERROR(
                        get_logger(),
                        "Rejected planner result: waypoint %zu has invalid pose geometry: %s. "
                        "Publishing an empty plan generation so the controller commands exact zero.",
                        index, waypoint_geometry_error->c_str()
                    );

                    // We can retry later but not immediately //
                    // Stop controller and stop bookkeeping   //
                    invalidate_active_plan("PLAN_REJECTED_INVALID_WAYPOINT", true);
                    finish_in_flight_request(token);
                    schedule_bounded_planning_retry("PLAN_REJECTED_INVALID_WAYPOINT");

                    return;
                }
            } // End for check waypoints

            // A planner response is executable only if it terminates at the mission goal //
            // that this manager is currently servicing.                                  //

            const PlanValidationResult endpoint_validation = validate_plan_endpoint(response->waypoints.waypoints.back().target);
            if (!endpoint_validation.valid) {

                if (endpoint_validation.status == "PLAN_REJECTED_GOAL_MISMATCH") {
                RCLCPP_ERROR(
                    get_logger(),
                    "Rejected planner result: final waypoint does not match active goal "
                    "(xy=%.3f m, z=%.3f m, yaw=%.3f rad; limits xy/z=%.3f m, yaw=%.3f rad). "
                    "Publishing an empty plan generation so the controller commands exact zero.",
                    endpoint_validation.position_error, endpoint_validation.height_error,
                    endpoint_validation.yaw_error, plan_goal_match_position_tolerance_,
                    plan_goal_match_yaw_tolerance_
                  );
                } // Different goal received

                else {
                    RCLCPP_ERROR(
                        get_logger(),
                        "Rejected planner result during final-waypoint validation: %s. "
                        "Publishing an empty plan generation so the controller commands exact zero.",
                        endpoint_validation.detail.c_str()
                    );
                }

                // We can retry later but not immediately //
                // Stop controller and stop bookkeeping   //
                invalidate_active_plan(endpoint_validation.status, true);
                finish_in_flight_request(token);
                schedule_bounded_planning_retry(endpoint_validation.status);

                return;
            } // End if - invalid endpoint

            // Points too far apart //
            if (!goal_only_plan) {
                for (std::size_t index = 0; index + 1 < waypoint_count; ++index) {

                    const auto & first = response->waypoints.waypoints[index].target;
                    const auto & second = response->waypoints.waypoints[index + 1U].target;

                    const double segment_length = std::hypot(
                        second.position.x - first.position.x,
                        second.position.y - first.position.y);

                    if (!std::isfinite(segment_length) || segment_length > maximum_path_segment_length_) {
                        RCLCPP_ERROR(
                            get_logger(),
                            "Rejected planner result: segment %zu -> %zu is %.3f m in XY, "
                            "exceeding maximum_path_segment_length=%.3f m.",
                            index, index + 1U, segment_length, maximum_path_segment_length_
                        );

                        // We can retry later but not immediately //
                        // Stop controller and stop bookkeeping   //
                        invalidate_active_plan("PLAN_REJECTED_SEGMENT_TOO_LONG", true);
                        finish_in_flight_request(token);
                        schedule_bounded_planning_retry("PLAN_REJECTED_SEGMENT_TOO_LONG");
                    
                        return;
                    } // End if points actually too far apart

                } // End for iterate points
            } // End if points too far apart

            if (!goal_only_plan) {
                const geometry_msgs::msg::Pose & penultimate_pose = response->waypoints.waypoints[waypoint_count - 2].target;
                const geometry_msgs::msg::Pose & final_pose = response->waypoints.waypoints.back().target;

                const double terminal_goal_connection_distance = std::hypot(
                    final_pose.position.x - penultimate_pose.position.x,
                    final_pose.position.y - penultimate_pose.position.y);
                RCLCPP_INFO(
                    get_logger(),
                    "planner terminal interpolated->exact-goal gap: %.3f m",
                    terminal_goal_connection_distance
                );
                if (!std::isfinite(terminal_goal_connection_distance) ||
                    terminal_goal_connection_distance > terminal_goal_connection_max_distance_){

                    RCLCPP_ERROR(
                        get_logger(),
                        "Rejected planner result: penultimate waypoint -> exact final goal "
                        "connection is %.3f m in XY, exceeding the configured %.3f m maximum. "
                        "Publishing an empty plan generation so the controller commands exact zero.",
                        terminal_goal_connection_distance, terminal_goal_connection_max_distance_
                    );

                    // We can retry later but not immediately //
                    // Stop controller and stop bookkeeping   //
                    invalidate_active_plan("PLAN_REJECTED_TERMINAL_GOAL_CONNECTION_TOO_LONG", true);
                    finish_in_flight_request(token);
                    schedule_bounded_planning_retry("PLAN_REJECTED_TERMINAL_GOAL_CONNECTION_TOO_LONG");

                    return;
                }
            } // End if strict check for final point compared to the pre-last point

            if (goal_only_plan) {
                const PlanValidationResult validation = validate_goal_only_plan(response->waypoints.waypoints.front().target);

                if (!validation.valid) {
                    RCLCPP_ERROR(
                        get_logger(), "Rejected planner goal-only result: %s.",
                        validation.detail.c_str()
                    );

                    // We can retry later but not immediately //
                    // Stop controller and stop bookkeeping   //
                    handle_planning_failure(validation.status);
                    finish_in_flight_request(token);
                    schedule_bounded_planning_retry(validation.status);
                
                    return;
                }
            } // End if goal only plan

            ////////////////////////////////////////
            // Prepare response to the controller //
            ////////////////////////////////////////


            // Stamp the admitted plan with manager time before exposing it to //
            // execution and visualization consumers                           //
            mrpt_msgs::msg::WaypointSequence validated_waypoints = response->waypoints;
            validated_waypoints.header.stamp = this->now();

            // The raw final waypoint has already passed active-goal endpoint validation, //
            // and the preceding executable planner endpoint has already passed the configured   //
            // terminal connection-distance gate. Remove only the synthetic final XY pose //
            // and preserve the requested goal orientation on the executable planner endpoint.   //
            // This prevents Pure Pursuit from treating the planner's final lattice-to-goal chord //
            // as executable forward/reverse motion.                                      //
            if (will_remove_appended_exact_goal) {
                const std::optional<double> requested_goal_yaw =
                    navigation_demo::math::planar_quaternion_yaw(
                        validated_waypoints.waypoints.back().target.orientation
                    );

                // validate_plan_endpoint() already established this invariant. Keep the //
                // mutation fail-closed if future endpoint-validation behavior changes.   //
                if (!requested_goal_yaw.has_value()) {
                    RCLCPP_ERROR(
                        get_logger(),
                        "Cannot remove planner-appended exact goal because its validated yaw "
                        "is no longer available. Publishing an empty plan generation."
                    );

                    invalidate_active_plan("PLAN_REJECTED_INVALID_ENDPOINT", true);
                    finish_in_flight_request(token);
                    schedule_bounded_planning_retry("PLAN_REJECTED_INVALID_ENDPOINT");
                    return;
                }

                geometry_msgs::msg::Quaternion requested_goal_yaw_only;
                requested_goal_yaw_only.z = std::sin(0.5 * requested_goal_yaw.value());
                requested_goal_yaw_only.w = std::cos(0.5 * requested_goal_yaw.value());

                validated_waypoints.waypoints.pop_back();
                validated_waypoints.waypoints.back().target.orientation =
                    requested_goal_yaw_only;

                RCLCPP_INFO(
                    get_logger(),
                    "Removed planner-appended exact-goal XY waypoint; publishing %zu executable "
                    "planner waypoints with the requested goal yaw on the final endpoint.",
                    validated_waypoints.waypoints.size()
                );
            }

            // Prepare nav message //
            nav_msgs::msg::Path path;
            path.header = validated_waypoints.header;
            path.poses.reserve(validated_waypoints.waypoints.size());

            // Copy waypoints //
            for (const mrpt_msgs::msg::Waypoint& waypoint : validated_waypoints.waypoints) {
                geometry_msgs::msg::PoseStamped pose;
                pose.header = path.header;
                pose.pose = waypoint.target;
                path.poses.push_back(std::move(pose));
            }

            navigation_demo::msg::GlobalPlan plan_msg;
            plan_msg.session_id = session_id_;

            // If strict candidate-grid admission succeeds, remember the exact grid //
            // revision that proved this path safe. The active-path validator can then //
            // wait for a newer grid revision instead of repeating the same sweep.     //
            std::optional<std::uint64_t> candidate_validated_grid_revision;
            std::optional<double> candidate_initial_progress_s;

            // The planner returned a valid-looking path, but while it was computing, the robot may have moved.   //
            // Is the robot still close enough to the beginning of this new path that we can safely switch to it? //
            if (!goal_only_plan) {

                // Robot pose //
                std::string robot_pose_failure;
                const std::optional<RobotPose2D> robot_pose =
                    lookup_fresh_robot_pose(robot_pose_failure);

                // Invalid pose //
                if (!robot_pose.has_value()) {
                    RCLCPP_ERROR(
                        get_logger(),
                        "Rejected planner result because response-time robot pose is not safely "
                        "available (%s).",
                        robot_pose_failure.c_str()
                    );

                    // We can retry later but not immediately //
                    // Stop controller and stop bookkeeping   //
                    invalidate_active_plan("PLAN_REJECTED_CURRENT_POSE_UNAVAILABLE", true);
                    finish_in_flight_request(token);
                    make_idle_goal_retry_eligible();

                    return;
                }

                const PathProjection projection =
                    project_point_to_polyline(
                        path,
                        robot_pose->x,
                        robot_pose->y,
                        0.0,
                        plan_admission_initial_projection_max_s_
                    );

                if (
                    !projection.valid ||
                    projection.distance > plan_admission_max_path_deviation_)
                {
                    RCLCPP_ERROR(
                        get_logger(),
                        "Rejected planner result: response-time robot pose is %.3f m from the "
                        "first %.3f m of candidate path; maximum allowed deviation is %.3f m.",
                        projection.distance, plan_admission_initial_projection_max_s_,
                        plan_admission_max_path_deviation_
                    );

                    // We can retry later but not immediately //
                    // Stop controller and stop bookkeeping   //
                    invalidate_active_plan("PLAN_REJECTED_CURRENT_POSE_DEVIATION", true);
                    finish_in_flight_request(token);
                    schedule_bounded_planning_retry("PLAN_REJECTED_CURRENT_POSE_DEVIATION");

                    return;
                }

                // Sweep a small amount behind the initial projection as well. This gives  //
                // the final fresh-pose check room for normal localization/backward jitter //
                // without creating an unchecked gap immediately behind the first pose.    //
                const double candidate_safety_start_s = std::max(
                    0.0,
                    projection.s - active_path_progress_backward_tolerance_m_
                );

                // Seed manager-side progress from the same bounded initial projection  //
                // used to admit this candidate. A final fresh-pose check below updates //
                // this again immediately before the candidate is committed.            //
                candidate_initial_progress_s = projection.s;

                // Optional strict admission gate. Do not expose this candidate to the  //
                // controller until the remaining path is footprint-clear on the newest //
                // authoritative occupancy-grid snapshot.                               //
                if (candidate_path_grid_admission_check_enabled_) {
                    nav_msgs::msg::OccupancyGrid::SharedPtr candidate_grid;
                    std::optional<rclcpp::Time> candidate_grid_stamp;
                    std::uint64_t candidate_grid_revision = 0;
                    std::uint64_t candidate_goal_generation = 0;

                    bool candidate_request_still_current = false;
                    {
                        std::lock_guard<std::mutex> lock(state_mutex_);

                        // The response must still belong to the currently tracked request //
                        // and current goal before spending time on the grid sweep.         //
                        candidate_request_still_current =
                            have_goal_ &&
                            request_in_flight_ &&
                            in_flight_request_token_.has_value() &&
                            in_flight_request_token_.value() == token &&
                            token == request_token_ &&
                            !in_flight_result_obsolete_;

                        if (candidate_request_still_current) {
                            candidate_grid = latest_grid_map_;
                            candidate_grid_stamp = last_grid_map_ros_time_;
                            candidate_grid_revision = latest_grid_revision_;
                            candidate_goal_generation = goal_generation_;
                        }
                    } // End lock

                    if (!candidate_request_still_current) {
                        RCLCPP_WARN(
                            get_logger(),
                            "planner candidate became obsolete before latest-grid admission; "
                            "it will not be published."
                        );

                        finish_in_flight_request(token);
                        make_idle_goal_retry_eligible();
                        return;
                    }

                    // The candidate check is fail-closed. Missing safety evidence is not //
                    // permission to publish a new executable path.                       //
                    if (!candidate_grid || !candidate_grid_stamp.has_value()) {
                        RCLCPP_ERROR(
                            get_logger(),
                            "Rejected planner candidate before publication because the "
                            "authoritative occupancy grid is unavailable."
                        );

                        invalidate_active_plan(
                            "PLAN_REJECTED_CANDIDATE_GRID_UNAVAILABLE",
                            true
                        );
                        finish_in_flight_request(token);
                        make_idle_goal_retry_eligible();
                        return;
                    }

                    // planning_inputs_ready() was checked earlier, but candidate validation //
                    // may happen later in the response callback. Verify freshness again.     //
                    if (grid_map_is_dynamic_) {
                        const double grid_age =
                            (this->now() - candidate_grid_stamp.value()).seconds();

                        if (
                            !std::isfinite(grid_age) ||
                            grid_age < 0.0 ||
                            grid_age > grid_map_max_age_sec_)
                        {
                            RCLCPP_ERROR(
                                get_logger(),
                                "Rejected planner candidate before publication because the "
                                "authoritative grid is stale (age=%.3f s, limit=%.3f s).",
                                grid_age,
                                grid_map_max_age_sec_
                            );

                            invalidate_active_plan(
                                "PLAN_REJECTED_CANDIDATE_STALE_GRID",
                                true
                            );
                            finish_in_flight_request(token);
                            make_idle_goal_retry_eligible();
                            return;
                        }
                    }

                    // Check from slightly behind the response-time projection so the   //
                    // final fresh-pose recheck may move backward within the configured //
                    // progress tolerance without exposing an unchecked path section.   //
                    const GridPathCheckResult candidate_grid_check =
                        path_check_on_grid(
                            path,
                            candidate_safety_start_s,
                            *candidate_grid
                        );

                    if (candidate_grid_check != GridPathCheckResult::CLEAR) {
                        const char* candidate_failure_status =
                            candidate_grid_check == GridPathCheckResult::COLLISION ?
                                "PLAN_REJECTED_CANDIDATE_PATH_BLOCKED" :
                            candidate_grid_check == GridPathCheckResult::OUT_OF_BOUNDS ?
                                "PLAN_REJECTED_CANDIDATE_PATH_OUT_OF_BOUNDS" :
                            candidate_grid_check == GridPathCheckResult::INVALID_GRID ?
                                "PLAN_REJECTED_CANDIDATE_INVALID_GRID" :
                                "PLAN_REJECTED_CANDIDATE_INVALID_PATH_GEOMETRY";

                        RCLCPP_ERROR(
                            get_logger(),
                            "Rejected planner candidate before publication: latest-grid "
                            "footprint sweep failed (%s).",
                            candidate_failure_status
                        );

                        // The candidate itself failed a completed safety admission check. //
                        // Keep the normal planner-failure retry policy bounded.            //
                        invalidate_active_plan(candidate_failure_status, true);
                        finish_in_flight_request(token);
                        schedule_bounded_planning_retry(candidate_failure_status);
                        return;
                    }

                    // The sweep itself may take non-trivial time. Recheck that its grid //
                    // evidence is still fresh at the actual admission decision.          //
                    if (grid_map_is_dynamic_) {
                        const double grid_age =
                            (this->now() - candidate_grid_stamp.value()).seconds();

                        if (
                            !std::isfinite(grid_age) ||
                            grid_age < 0.0 ||
                            grid_age > grid_map_max_age_sec_)
                        {
                            RCLCPP_ERROR(
                                get_logger(),
                                "Rejected planner candidate because the grid safety proof "
                                "became stale during admission (age=%.3f s, limit=%.3f s).",
                                grid_age,
                                grid_map_max_age_sec_
                            );

                            invalidate_active_plan(
                                "PLAN_REJECTED_CANDIDATE_STALE_GRID",
                                true
                            );
                            finish_in_flight_request(token);
                            make_idle_goal_retry_eligible();
                            return;
                        }
                    }

                    bool admission_snapshot_still_current = false;
                    {
                        std::lock_guard<std::mutex> lock(state_mutex_);

                        admission_snapshot_still_current =
                            have_goal_ &&
                            goal_generation_ == candidate_goal_generation &&
                            request_in_flight_ &&
                            in_flight_request_token_.has_value() &&
                            in_flight_request_token_.value() == token &&
                            token == request_token_ &&
                            !in_flight_result_obsolete_ &&
                            latest_grid_map_ == candidate_grid &&
                            latest_grid_revision_ == candidate_grid_revision;
                    } // End lock

                    if (!admission_snapshot_still_current) {
                        RCLCPP_WARN(
                            get_logger(),
                            "planner candidate latest-grid safety proof was superseded by newer "
                            "goal/request/grid state; the candidate will not be published."
                        );

                        // State/input churn is not a planner failure, so do not charge the //
                        // bounded planner-failure retry budget.                           //
                        finish_in_flight_request(token);
                        make_idle_goal_retry_eligible();
                        return;
                    }

                    candidate_validated_grid_revision =
                        candidate_grid_revision;

                    RCLCPP_DEBUG(
                        get_logger(),
                        "planner candidate passed latest-grid admission on revision %llu "
                        "from projected path s=%.3f m.",
                        static_cast<unsigned long long>(
                            candidate_grid_revision),
                        projection.s
                    );
                } // End if candidate admission enabled

                // The candidate-grid sweep above may take non-trivial time while the base //
                // continues following the currently active controller command. Re-read TF //
                // immediately before commit and prove that the robot is still attached to //
                // the same bounded neighborhood of this candidate path.                   //
                std::string final_robot_pose_failure;
                const std::optional<RobotPose2D> final_robot_pose =
                    lookup_fresh_robot_pose(final_robot_pose_failure);

                if (!final_robot_pose.has_value()) {
                    RCLCPP_ERROR(
                        get_logger(),
                        "Rejected planner candidate before final commit because the fresh "
                        "post-admission robot pose is unavailable (%s).",
                        final_robot_pose_failure.c_str()
                    );

                    invalidate_active_plan(
                        "PLAN_REJECTED_FINAL_POSE_UNAVAILABLE",
                        true
                    );
                    finish_in_flight_request(token);
                    make_idle_goal_retry_eligible();
                    return;
                }

                const double final_projection_max_s =
                    projection.s + active_path_progress_max_forward_jump_m_;

                // Search from path start only up to the bounded forward window. Using a   //
                // zero lower bound lets us detect whether the robot actually moved behind //
                // candidate_safety_start_s instead of silently clamping the projection to //
                // that boundary. The upper bound still prevents a far self-intersection   //
                // from becoming the selected branch.                                      //
                const PathProjection final_projection =
                    project_point_to_polyline(
                        path,
                        final_robot_pose->x,
                        final_robot_pose->y,
                        0.0,
                        final_projection_max_s
                    );

                if (
                    !final_projection.valid ||
                    !std::isfinite(final_projection.distance) ||
                    final_projection.distance > plan_admission_max_path_deviation_)
                {
                    RCLCPP_ERROR(
                        get_logger(),
                        "Rejected planner candidate before final commit: fresh robot pose "
                        "is %.3f m from the bounded candidate-path neighborhood; maximum "
                        "allowed deviation is %.3f m.",
                        final_projection.distance,
                        plan_admission_max_path_deviation_
                    );

                    invalidate_active_plan(
                        "PLAN_REJECTED_FINAL_POSE_DEVIATION",
                        true
                    );
                    finish_in_flight_request(token);
                    schedule_bounded_planning_retry(
                        "PLAN_REJECTED_FINAL_POSE_DEVIATION"
                    );
                    return;
                }

                // If the newest projection moved farther backward than the section proven //
                // clear above, the controller would have to traverse an unchecked gap to  //
                // join the candidate. Reject and obtain a fresh plan instead.             //
                if (final_projection.s + 1.0e-12 < candidate_safety_start_s) {
                    RCLCPP_ERROR(
                        get_logger(),
                        "Rejected planner candidate before final commit: fresh projection "
                        "s=%.3f m moved behind the admitted safety start s=%.3f m.",
                        final_projection.s,
                        candidate_safety_start_s
                    );

                    invalidate_active_plan(
                        "PLAN_REJECTED_FINAL_POSE_BEHIND_SAFETY_SWEEP",
                        true
                    );
                    finish_in_flight_request(token);
                    schedule_bounded_planning_retry(
                        "PLAN_REJECTED_FINAL_POSE_BEHIND_SAFETY_SWEEP"
                    );
                    return;
                }

                // Use the newest geometric evidence as the initial progress seed for the  //
                // plan that is actually about to be exposed to the controller.            //
                candidate_initial_progress_s = final_projection.s;
            } // End if - normal multi-pose path

            bool final_commit_allowed = false;

            // Update our state //
            {
                std::lock_guard<std::mutex> lock(state_mutex_);

                // Final ownership gate before making the candidate active. This is mostly //
                // defensive with the current single-threaded executor, but also prevents  //
                // stale publication if callback concurrency is introduced later.          //
                const bool candidate_grid_proof_still_current =
                    !candidate_path_grid_admission_check_enabled_ ||
                    goal_only_plan ||
                    (
                        candidate_validated_grid_revision.has_value() &&
                        latest_grid_revision_ ==
                            candidate_validated_grid_revision.value()
                    );

                final_commit_allowed =
                    have_goal_ &&
                    request_in_flight_ &&
                    in_flight_request_token_.has_value() &&
                    in_flight_request_token_.value() == token &&
                    token == request_token_ &&
                    !in_flight_result_obsolete_ &&
                    response_goal_generation.has_value() &&
                    response_goal_generation.value() == goal_generation_ &&
                    candidate_grid_proof_still_current;

                if (final_commit_allowed) {
                    plan_msg.plan_id = ++plan_id_;
                    active_plan_valid_ = true;
                    active_plan_id_ = plan_msg.plan_id;
                    active_plan_goal_generation_ = goal_generation_;
                    active_plan_path_ = path;

                    if (
                        active_path_progress_tracking_enabled_ &&
                        !goal_only_plan &&
                        candidate_initial_progress_s.has_value())
                    {
                        active_plan_progress_s_ =
                            candidate_initial_progress_s.value();
                    }
                    else {
                        active_plan_progress_s_.reset();
                    }

                    // A successfully accepted plan clears consecutive planner-failure retries. //
                    planning_retry_count_ = 0;
                    planning_retry_limit_reached_ = false;

                    // Strict admission has already proven this exact plan clear on this grid //
                    // revision. When the feature is disabled, preserve the old behavior and //
                    // require normal active-path validation after publication.              //
                    if (
                        candidate_path_grid_admission_check_enabled_ &&
                        !goal_only_plan &&
                        candidate_validated_grid_revision.has_value())
                    {
                        active_plan_validated_grid_revision_ =
                            candidate_validated_grid_revision;
                    }
                    else {
                        active_plan_validated_grid_revision_.reset();
                    }

                    // A new plan must not inherit the previous plan's validation-rate cooldown. //
                    // If the current revision was already credited above, the next NEW revision //
                    // is still immediately eligible for checking.                               //
                    last_grid_path_validation_steady_time_.reset();

                    last_plan_ros_time_ = this->now();
                }
            } // End Lock

            if (!final_commit_allowed) {
                RCLCPP_WARN(
                    get_logger(),
                    "planner result became obsolete before final plan commit; not publishing it."
                );

                finish_in_flight_request(token);
                make_idle_goal_retry_eligible();
                return;
            }

            plan_msg.path = path;

            // Send plan //
            global_plan_pub_->publish(plan_msg);
            path_visualization_pub_->publish(path);

            publish_status(goal_only_plan ? "ACTIVE_GOAL_ONLY_PLAN" : "ACTIVE_PLAN");

            if (goal_only_plan) {
                RCLCPP_INFO(
                    get_logger(),
                    "Accepted global plan #%llu in guarded goal-only mode; the controller "
                    "may stop and align yaw but must not translate.",
                    static_cast<unsigned long long>(plan_msg.plan_id)
                );
            }
            else {
                RCLCPP_INFO(
                    get_logger(), "Accepted global plan #%llu with %zu poses.",
                    static_cast<unsigned long long>(plan_msg.plan_id), path.poses.size()
                );
            }

            // Clear - success //
            finish_in_flight_request(token);
        } // End of func plan_response_callback

        void goal_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg){
            if (msg->header.frame_id != global_frame_) {
                RCLCPP_ERROR(
                    get_logger(),
                    "Rejected mission goal in frame '%s'. planner MakePlanTo interprets target "
                    "coordinates in planner frame '%s'.",
                    msg->header.frame_id.c_str(), global_frame_.c_str()
                );

                publish_status("GOAL_REJECTED_WRONG_FRAME");

                return;
            }

            // Invalid pose //
            const std::optional<std::string> goal_geometry_error = pose_geometry_error(msg->pose);
            if (goal_geometry_error.has_value()) {
                RCLCPP_ERROR(
                    get_logger(),
                    "Rejected mission goal with invalid pose geometry: %s.",
                    goal_geometry_error->c_str()
                );

                publish_status("GOAL_REJECTED_INVALID_POSE");
                return;
            }

            // Update goal and invalidate an old plan request if needed //
            bool waiting_for_previous_request = false;
            {
              std::lock_guard<std::mutex> lock(state_mutex_);

              waiting_for_previous_request = request_in_flight_;

              if (request_in_flight_) {
                // ROS 2 services are not cancellable. Keep the old call physically    //
                // in-flight until its response arrives, but make its result unusable. //
                in_flight_result_obsolete_ = true;
              }

              active_goal_ = *msg;
              have_goal_ = true;
              ++goal_generation_;
              planning_retry_count_ = 0;
              planning_retry_limit_reached_ = false;
              last_request_ros_time_.reset();
              reset_collision_monitor_replan_state_locked(true);
              ++request_token_;

            } // End lock

            // New goal stop controller //
            invalidate_active_plan("PLANNING_NEW_GOAL", true);

            // Other plan request was active //
            if (waiting_for_previous_request) {
                RCLCPP_WARN(
                    get_logger(),
                    "New goal queued behind the outstanding planner service call. A normal "
                    "response will be drained and discarded; a hung call will enter timeout "
                    "recovery and require a planner restart before the replacement is sent."
                );

                publish_status("WAITING_FOR_PREVIOUS_PLANNER_CALL");

                return;
            }
            else
                // Request a new plan from planner if no other request was active //
                request_plan("NEW_GOAL");

        } // End func goal_callback

        void cancel_callback(const std_msgs::msg::Empty::SharedPtr) {
            {
                std::lock_guard<std::mutex> lock(state_mutex_);

                // We send a new plan request -> make it obsolete //
                if (request_in_flight_)
                    in_flight_result_obsolete_ = true;

                have_goal_ = false;
                planning_retry_count_ = 0;
                planning_retry_limit_reached_ = false;
                last_request_ros_time_.reset();
                reset_collision_monitor_replan_state_locked(true);
                ++request_token_;
            } // End lock

            // Stop controller //
            invalidate_active_plan("CANCELLED", true);

            RCLCPP_WARN(
                get_logger(),
                "Navigation goal cancelled; global plan invalidated. Any outstanding planner "
                "service call will be drained if it returns normally; a hung call will still "
                "be detached after its timeout and placed behind the planner-restart gate."
            );
        } // End func cancel_callback

        // Handshake if the controller has reached the goal //
        void controller_completion_callback(const navigation_demo::msg::ControllerCompletion::SharedPtr msg){

            // Manager and controller session mismatch //
            if (msg->session_id != session_id_) {
                RCLCPP_WARN(
                    get_logger(),
                    "Ignored controller completion from stale manager session=%llu; current session=%llu.",
                    static_cast<unsigned long long>(msg->session_id),
                    static_cast<unsigned long long>(session_id_)
                );

              return;
            }

            // We always start from 1 //
            if (msg->plan_id == 0) {
                RCLCPP_DEBUG(get_logger(), "Ignored controller completion with reserved plan_id=0.");
                return;
            }

            // Not reached //
            if (!msg->goal_reached) {
                RCLCPP_DEBUG(
                    get_logger(), "Controller acknowledged plan #%llu as not complete.",
                    static_cast<unsigned long long>(msg->plan_id)
                );

              return;
            }

            bool accepted = false;
            std::optional<std::uint64_t> active_plan_id;

            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                active_plan_id = active_plan_id_;
                if (
                    have_goal_ && active_plan_valid_ && active_plan_id_.has_value() &&
                    msg->plan_id == active_plan_id_.value()) {

                    if (request_in_flight_)
                        in_flight_result_obsolete_ = true; // Make requested plan obsolete

                    have_goal_ = false; // Remove goal
                    planning_retry_count_ = 0;
                    planning_retry_limit_reached_ = false;
                    active_plan_progress_s_.reset();

                    // Clear collision monitor timers for in vs out vel //
                    reset_collision_monitor_replan_state_locked(true);
                    ++request_token_;
                    accepted = true;
                } // End if
            } // End lock


            // Something went wrong //
            if (!accepted) {
                if (active_plan_id.has_value()) {
                    RCLCPP_WARN(
                        get_logger(),
                        "Ignored stale/mismatched goal completion for plan #%llu; active plan is #%llu.",
                        static_cast<unsigned long long>(msg->plan_id),
                        static_cast<unsigned long long>(active_plan_id.value())
                    );
                }
                else {
                    RCLCPP_DEBUG(
                        get_logger(),
                        "Ignored goal completion for plan #%llu because there is no active executable plan.",
                        static_cast<unsigned long long>(msg->plan_id)
                    );
                }

                return;
            }
            else{

                // Retain the final plan. The controller has already published an immediate //
                // zero command and verified stopped/yaw tolerances for this exact plan ID. //
                publish_status("GOAL_REACHED");

                RCLCPP_INFO(
                    get_logger(),
                    "Controller reported goal reached for active plan #%llu; periodic replanning "
                    "stopped and final plan retained.",
                    static_cast<unsigned long long>(msg->plan_id)
                );
            } // Goal reached
        } // End func controller_completion_callback

        void general_replan_request_callback(
            const std_msgs::msg::UInt64::SharedPtr msg)
        {
            // Same plan-generation correlation as terminal recovery, but a
            // distinct reason: the controller cannot safely continue current
            // tracking (e.g. blocked alignment or stalled progress). Reject stale IDs.
            std::optional<std::uint64_t> active_plan_id;
            bool have_goal = false;
            bool active_plan_valid = false;
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                have_goal = have_goal_;
                active_plan_valid = active_plan_valid_;
                active_plan_id = active_plan_id_;
            }
            if (!have_goal || !active_plan_valid || !active_plan_id.has_value() ||
                msg->data != active_plan_id.value())
            {
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 1000,
                    "Ignored stale/invalid controller general replan request for plan #%llu",
                    static_cast<unsigned long long>(msg->data));
                return;
            }
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 1000,
                "Controller requested general replan for plan #%llu; requesting fresh plan",
                static_cast<unsigned long long>(msg->data));
            request_plan("CONTROLLER_GENERAL_RECOVERY");
        }

        void terminal_replan_request_callback(
            const std_msgs::msg::UInt64::SharedPtr msg)
        {
            std::optional<std::uint64_t> active_plan_id;
            bool have_goal = false;
            bool active_plan_valid = false;

            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                have_goal = have_goal_;
                active_plan_valid = active_plan_valid_;
                active_plan_id = active_plan_id_;
            }

            // Dedicated event messages are correlated to the exact active plan
            // generation. A delayed event from an older plan cannot trigger work
            // for a newer plan.
            if (
                !have_goal ||
                !active_plan_valid ||
                !active_plan_id.has_value())
            {
                RCLCPP_DEBUG(
                    get_logger(),
                    "Ignored controller terminal-recovery request for plan #%llu "
                    "because no executable active goal/plan exists.",
                    static_cast<unsigned long long>(msg->data)
                );
                return;
            }

            if (msg->data != active_plan_id.value()) {
                RCLCPP_WARN(
                    get_logger(),
                    "Ignored stale controller terminal-recovery request for plan #%llu; "
                    "active plan is #%llu.",
                    static_cast<unsigned long long>(msg->data),
                    static_cast<unsigned long long>(active_plan_id.value())
                );
                return;
            }

            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 1000,
                "Controller requested terminal position recovery for active plan #%llu. "
                "Requesting a fresh obstacle-aware planner path to the existing mission goal.",
                static_cast<unsigned long long>(msg->data)
            );

            // request_plan() owns request serialization, readiness checks, goal-only
            // precheck, retry limits, and planner-restart gating. If it is busy now,
            // APP repeats this volatile event at a bounded rate while holding zero.
            request_plan("CONTROLLER_TERMINAL_RECOVERY");
        }

        ///////////////////////////////////////////////////////////////////////////////////////////
        // Main coordinator loop: validate state, manage replanning, and handle planner requests //
        ///////////////////////////////////////////////////////////////////////////////////////////
        void manager_tick() {     
            const rclcpp::Time now = this->now();

            // Startup gate:
            // Start the manager process immediately so its fail-closed startup
            // invalidation is published, but do not run normal planning/replanning
            // logic until the authoritative grid, robot TF, and planner service are
            // all available. This is deterministic and avoids a fixed launch sleep.
            if (!startup_ready_) {
                const ReadinessResult readiness = planning_inputs_ready();

                if (!readiness.ready) {
                    publish_status(readiness.status);
                    return;
                }

                if (!planner_client_->service_is_ready()) {
                    RCLCPP_INFO_THROTTLE(
                        get_logger(), *get_clock(), 2000,
                        "Startup gate: waiting for planner service '%s'.",
                        planner_service_.c_str()
                    );
                    publish_status("WAITING_FOR_PLANNER");
                    return;
                }

                startup_ready_ = true;
                publish_status("READY");

                RCLCPP_INFO(
                    get_logger(),
                    "Startup gate released: authoritative grid, robot TF, and planner "
                    "service are ready. Normal planning is now enabled."
                );
            }

            report_manager_tick_rate();
            const bool periodic_replanning_active = periodic_replanning_enabled();

            // Update collision monitor vars and timers                             //
            // We might be on hold and stay on hold or release it                   //
            // A STOP-triggered replan retains the old path but places a downstream //
            // protective hold on cmd_vel.                                          //
            update_collision_monitor_protective_release(now);

            // Local snapshot //
            bool have_goal = false;
            bool request_in_flight = false;
            bool active_goal_only_plan = false;
            bool active_plan_valid = false;
            bool planner_restart_required = false;
            bool planner_restart_unavailable_seen = false;
            bool in_flight_timeout_reported = false;
            bool planning_retry_limit_reached = false;
            geometry_msgs::msg::PoseStamped active_goal;
            std::uint64_t goal_generation = 0;
            std::optional<std::uint64_t> active_plan_goal_generation;
            std::optional<PlanRequestReason> in_flight_request_reason;
            std::optional<PlanRequestReason> planner_restart_origin_reason;
            std::optional<std::uint64_t> planner_restart_origin_goal_generation;
            std::optional<rclcpp::Time> request_start;
            std::optional<rclcpp::Time> last_request;
            std::optional<rclcpp::Time> last_plan;

            // Fill out snapshot //
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                have_goal = have_goal_;
                request_in_flight = request_in_flight_;
                active_plan_valid = active_plan_valid_;
                planner_restart_required = planner_restart_required_;
                planner_restart_unavailable_seen = planner_restart_unavailable_seen_;
                in_flight_timeout_reported = in_flight_timeout_reported_;
                planning_retry_limit_reached = planning_retry_limit_reached_;
                if (have_goal_) 
                    active_goal = active_goal_;

                goal_generation = goal_generation_;
                active_plan_goal_generation = active_plan_goal_generation_;
                active_goal_only_plan =
   	            active_plan_valid_ &&
                    active_plan_goal_generation_.has_value() &&
                    active_plan_goal_generation_.value() == goal_generation_ &&
                    active_plan_path_.poses.size() == 1;
                in_flight_request_reason = in_flight_request_reason_;
                planner_restart_origin_reason = planner_restart_origin_reason_;
                planner_restart_origin_goal_generation = planner_restart_origin_goal_generation_;
                request_start = request_start_ros_time_;
                last_request = last_request_ros_time_;
                last_plan = last_plan_ros_time_;
            } // End lock

            // A timed-out planner request was detached locally. The old server may still   //
            // be executing it, so no new request is allowed until the service has been    //
            // observed DOWN and then UP again. A still-valid active path may continue,    //
            // but restart observation must run independently every manager tick.          //
            if (planner_restart_required) {

                // If an old executable path still exists, allow it to continue only while //
                // the planning inputs remain fresh and its remaining corridor stays SAFE. //
                if (have_goal && active_plan_valid) {

                    const ReadinessResult readiness = planning_inputs_ready();

                    if (!readiness.ready) {

                        // Stop controller //
                        handle_planning_failure(readiness.status);
                        active_plan_valid = false;
                    }
                    else {

                        const ActivePathValidationResult validation =
                            validate_remaining_active_path_on_latest_grid();

                        if (validation.safety != ActivePathSafety::SAFE) {
                            RCLCPP_WARN(
                                get_logger(),
                                "Active-path validation failed during planner restart (reason=%s).",
                                active_path_validation_code_name(validation.code)
                            );

                            // Stop controller //
                            handle_planning_failure(
                                validation.safety == ActivePathSafety::BLOCKED ?
                                    "ACTIVE_PLAN_BLOCKED_DURING_PLANNER_RESTART" :
                                    "ACTIVE_PLAN_SAFETY_UNKNOWN_DURING_PLANNER_RESTART"
                            );

                            active_plan_valid = false;
                        }
                    }
                }

                // Independently watch the planner service on every tick. A SAFE old path //
                // does not remove the requirement to observe the old service disappear.   //
                const bool planner_ready = planner_client_->service_is_ready();

                // We must first observe the old planner service disappear. //
                if (!planner_restart_unavailable_seen) {

                    if (!planner_ready) {
                        {
                            std::lock_guard<std::mutex> lock(state_mutex_);
                            planner_restart_unavailable_seen_ = true;
                        }

                        publish_status("WAITING_FOR_PLANNER_RESTART");

                        RCLCPP_WARN(
                            get_logger(),
                            "Timed-out planner request was detached from the client pending table and "
                            "the old planner service is now unavailable. Waiting for a fresh server "
                            "instance before allowing another request."
                        );
                    }
                    else {
                        publish_status("PLAN_TIMEOUT_WAITING_FOR_PLANNER_RESTART");
                    }

                    return;
                }

                // The service was already observed DOWN; wait until it comes back UP. //
                if (!planner_ready) {
                    publish_status("WAITING_FOR_PLANNER_RESTART");
                    return;
                }

                // DOWN -> UP has now been observed. The restart gate can be released. //
                {
                    std::lock_guard<std::mutex> lock(state_mutex_);

                    planner_restart_required_ = false;
                    planner_restart_unavailable_seen_ = false;
                    planner_restart_origin_reason_.reset();
                    planner_restart_origin_goal_generation_.reset();

                    last_request_ros_time_.reset();

                    ++request_token_;

                    have_goal = have_goal_;
                    goal_generation = goal_generation_;
                }

                RCLCPP_WARN(
                    get_logger(),
                    "planner service disappeared and returned after a timed-out detached call; "
                    "the new planner instance is eligible for a fresh request."
                );

                publish_status("PLANNER_RESTARTED_AFTER_TIMEOUT");

                if (have_goal) {

                    const bool timeout_belongs_to_current_goal =
                        planner_restart_origin_goal_generation.has_value() &&
                        planner_restart_origin_goal_generation.value() == goal_generation;

                    // The detached timeout belonged to an older goal generation. Do not //
                    // charge the current goal's retry budget; just plan the current goal. //
                    if (!timeout_belongs_to_current_goal) {
                        RCLCPP_WARN(
                            get_logger(),
                            "Planner restart recovery completed for timed-out work from an older "
                            "goal generation. The current goal retry budget is unchanged."
                        );

                        request_plan("PLANNER_RESTART_RECOVERY");
                    }

                    // A timed-out PERIODIC refresh is unnecessary if the same-goal active //
                    // path is still safely executable in the terminal region.             //
                    else if (
                        planner_restart_origin_reason.has_value() &&
                        planner_restart_origin_reason.value() == PlanRequestReason::PERIODIC &&
                        periodic_request_can_be_abandoned_in_terminal_region())
                    {
                        publish_status("PLANNER_RESTARTED_TERMINAL_REPLAN_SUPPRESSED");
                    }
                    else if (schedule_bounded_planning_retry("PLAN_TIMEOUT")) {

                        request_plan("PLANNER_RESTART_RECOVERY");
                    }
                }

                return;
            } // End if planner restart required
            
            ////////////////////
            // Planner exists //
            ////////////////////

            // There is currently no mission goal, but an old planner-A service request may still be physically running. //
            if (!have_goal) {

                // request is active and there is a timer //
                if (request_in_flight && request_start.has_value()) {

                    // How much it runs already //
                    const double request_age = (now - request_start.value()).seconds();

                    // If timeout occured -> make this request old //
                    if (request_age > planner_response_timeout_sec_) {
                        if (mark_in_flight_request_timed_out()){

                            // No mission goal remains, but the old planner call may still be running on the //
                            // server. Detach the timed-out client request and require a planner restart so //
                            // a future goal cannot send a new request to the same potentially hung server. //
                            // planner_restart_required_ is set to true                                     //
                            (void)detach_timed_out_request_for_restart_recovery();
                        }
                    }
                }

                return;
            }

            // The current goal exhausted its bounded planner retries. Stay fail-closed //
            // until a new goal explicitly resets the retry state.                      //
            if (planning_retry_limit_reached)
                return;

            // Data are available //
            const ReadinessResult readiness = planning_inputs_ready();
            if (!readiness.ready) {

                // Required planning/safety inputs are unavailable. The active plan cannot //
                // continue and any outstanding planner result is no longer admissible.    //
                mark_in_flight_result_obsolete();
                handle_planning_failure(readiness.status);
                
                // If no outstanding request owns recovery, make this unresolved goal //
                // immediately retryable once TF/grid freshness returns.              //
                make_idle_goal_retry_eligible();
    
                // Input failure must not disable planner timeout recovery. A hung request //
                // still needs to be detached and placed behind the planner-restart gate.  //
                if (request_in_flight && request_start.has_value()) {

                    const double request_age =
                        (now - request_start.value()).seconds();

                    if (
                        std::isfinite(request_age) &&
                        request_age > planner_response_timeout_sec_ &&
                        mark_in_flight_request_timed_out()){
                        (void)detach_timed_out_request_for_restart_recovery();
                    }
                }
                return;
            }

            // If the remaining active path is BLOCKED or cannot be proven SAFE, the helper  //
            // already invalidates the current plan and either requests a replacement planner //
            // plan or waits for the already-running serialized planner request. Stop this   //
            // manager tick so no additional replanning logic runs.                          //
            if (handle_active_path_grid_validation()) 
                return;
                
            // A goal-only plan depends on the CURRENT robot pose, not only on the latest //
            // occupancy-grid revision. The base may be displaced or localization may     //
            // shift without receiving a new grid, so continuously revalidate the exact   //
            // in-place execution while a one-pose plan is active.                        //
            if (active_goal_only_plan) {

                const ActivePathValidationResult validation = validate_remaining_active_path_on_latest_grid();

                // The goal-only plan is no longer executable from the current robot pose. //
                // Stop using it and obtain a normal translational path to the same goal.  //
                if (validation.safety != ActivePathSafety::SAFE) {

                    RCLCPP_WARN(
                        get_logger(),
                        "Active goal-only plan is no longer safely executable "
                        "(reason=%s). Invalidating it and requesting a translational plan.",
                        active_path_validation_code_name(validation.code)
                    );

                    handle_planning_failure(
                        validation.safety == ActivePathSafety::BLOCKED ?
                            "ACTIVE_GOAL_ONLY_ROTATION_BLOCKED" :
                            "ACTIVE_GOAL_ONLY_SAFETY_UNKNOWN"
                    );

                    make_idle_goal_retry_eligible();

                    // If another planner request is already active, request_plan() safely //
                    // does nothing and that serialized request remains responsible.       //
                    request_plan("GOAL_ONLY_RECOVERY");

                    return;
                }
            }

            // Check if we should stop periodic replanning if we are close to the goal //
            bool suppress_periodic_replan_for_terminal_approach = false;
            double robot_goal_distance = std::numeric_limits<double>::infinity();
            if (
                terminal_approach_periodic_replan_suppression_enabled_ &&
                periodic_replanning_active && active_plan_valid &&
                active_plan_goal_generation.has_value() &&
                active_plan_goal_generation.value() == goal_generation){
             
                // Get pose of robot // 
                std::string robot_pose_failure;
                const auto robot_pose = lookup_fresh_robot_pose(robot_pose_failure);
                
                if (!robot_pose.has_value()) {
                    
                    // Stop controller //
                    handle_planning_failure(robot_pose_failure);

                    return;
                }

                robot_goal_distance = std::hypot(
                    robot_pose->x - active_goal.pose.position.x,
                    robot_pose->y - active_goal.pose.position.y);
                suppress_periodic_replan_for_terminal_approach =
                    std::isfinite(robot_goal_distance) &&
                    robot_goal_distance > goal_only_position_tolerance_ &&
                    robot_goal_distance <= terminal_approach_distance_;

            } // End if suppress_periodic_replan_for_terminal_approach

            // This block handles a planner-A request is still in flight and has exceeded its allowed response time.   //
            // The special complication is that a periodic replan may be allowed to time out near the goal without // 
            // stopping the robot, provided the existing path is still proven safe.                                //
            if (request_in_flight && request_start.has_value()) {
            
                const double request_age = (now - request_start.value()).seconds();
              
                if (request_age > planner_response_timeout_sec_) {
                
                    // Is this timed-out request only a periodic refresh, and can I safely continue //
                    // the already-active path near the goal without needing its result?            //
                    const bool periodic_terminal_abandonment_safe =
                                    in_flight_request_reason.has_value() &&
                                    in_flight_request_reason.value() == PlanRequestReason::PERIODIC &&
                                    periodic_request_can_be_abandoned_in_terminal_region();

                    // Handle this timeout type only once and make old (in flight) result of planner unusable //
                    if (!in_flight_timeout_reported && mark_in_flight_request_timed_out()) {

                        // Safe -> old plan is safe but in flight result is now obsolete //
                        if (periodic_terminal_abandonment_safe) {
                            RCLCPP_WARN(
                                get_logger(),
                                "PERIODIC_REPLAN exceeded the %.2f s response timeout after the robot "
                                "entered the terminal region. The planner result is obsolete, but the "
                                "currently executing same-goal path is footprint-clear on the latest "
                                "authoritative grid, so it remains active.",
                                planner_response_timeout_sec_
                            );

                            publish_status("PERIODIC_REPLAN_ABANDONED_TERMINAL_APPROACH");
                        } 
                        // Not safe //
                        else {
                            RCLCPP_ERROR(
                                get_logger(),
                                "planner planning request exceeded the %.2f s end-to-end response "
                                "timeout. The result is obsolete and no safe terminal periodic "
                                "continuation was proven; invalidating the active path.",
                                planner_response_timeout_sec_
                            );

                            // Stop controller //
                            handle_planning_failure("PLAN_TIMEOUT");
                        }

                        // The planner request has timed out and its result is already obsolete. Try to  //
                        // remove only the ROS 2 client's pending-response entry. If removal succeeds,  //
                        // the server may still be executing the old request, so enter the restart gate //
                        // before allowing any future planner request.                                   //
                        if (detach_timed_out_request_for_restart_recovery()) {

                            // Detach succeeded: local in-flight request bookkeeping has been cleared. //
                            // New planner requests are now blocked until the planner service is        //
                            // observed to disappear and return.                                       //
                            RCLCPP_ERROR(
                                get_logger(),
                                "Removed the timed-out planner request from the client pending table. "
                                "This does NOT cancel server work, so retries are blocked until DDS "
                                "observes the planner service disappear and return."
                            );
                        }
                        else {

                            // Detach failed: keep tracking the timed-out request. Its eventual result //
                            // is already obsolete, so the response callback will only drain/discard   //
                            // it. Request serialization prevents another planner call in the meantime. //
                            RCLCPP_WARN(
                                get_logger(),
                                "Timed-out planner request could not be removed from the pending table; "
                                "its callback remains responsible for draining the completed call. "
                                "No overlapping retry will be sent."
                            );
                        }
                    
                        return;
                    } // End if timeout response

                    // The timeout was already handled, but the request is still tracked because //
                    // detaching it failed. Its eventual planner result is already obsolete and    //
                    // cannot become active. While the request remains in flight, only allow the  //
                    // existing path to continue if this is still the safe periodic terminal case. //
                    if (in_flight_timeout_reported) {

                        // Safe degraded continuation: keep following the current same-goal path //
                        // while the timed-out periodic request remains outstanding.             //
                        if (periodic_terminal_abandonment_safe) {
                            publish_status("PERIODIC_REPLAN_ABANDONED_TERMINAL_APPROACH");
                        }

                        // The degraded-continuation condition is no longer valid. Stop the //
                        // current plan; the timed-out planner result remains unusable.     //
                        else {
                            // Stop controller //
                            handle_planning_failure("PLAN_TIMEOUT");
                            return;
                        }
                    } 

                } // End if request exceeded response timeout
            } // End if request in flight


            // The active plan is older than the expected periodic refresh interval.       //
            // Revalidate it on the newest grid: SAFE keeps the old plan while either      //
            // waiting for the current planner request or starting a new periodic request;  //
            // BLOCKED or UNKNOWN stops the plan.                                          //
            if (
                periodic_replanning_active &&
                active_plan_valid &&
                !active_goal_only_plan &&
                last_plan.has_value() &&
                !suppress_periodic_replan_for_terminal_approach){
                
                // The periodic refresh becomes late immediately after one configured //
                // replan interval.                                                     //
                const double maximum_plan_age = 1.0 / replan_rate_hz_;
                const double plan_age = (now - last_plan.value()).seconds();

                // A negative age means ROS time is inconsistent with the stored plan time. //
                // Fail closed because refresh timing can no longer be trusted.             //
                if (plan_age < 0.0) {
                    // Stop controller //
                    handle_planning_failure("PLAN_TIME_INVALID");
                    return;
                }

                // The accepted plan has not been refreshed within the expected period //
                if (plan_age > maximum_plan_age) {

                    // Before stopping, check whether the remaining current path is still   //
                    // geometrically attached to the robot and collision-free on the latest //
                    // authoritative occupancy grid.                                        //
                    const ActivePathValidationResult validation = validate_remaining_active_path_on_latest_grid();

                    // Planner refresh is late, but the current path is still SAFE. Keep //
                    // following the old plan and report degraded planner health.        //
                    if (validation.safety == ActivePathSafety::SAFE) {
                        RCLCPP_WARN_THROTTLE(
                            get_logger(), *get_clock(), 2000,
                            "Periodic global-plan refresh is late (age %.3f s, limit %.3f s), "
                            "but the remaining active path is clear on the latest grid "
                            "(path deviation %.3f m, remaining %.3f m). Continuing in degraded "
                            "planner-health state while requesting a refresh.",
                            plan_age,
                            maximum_plan_age,
                            validation.path_deviation,
                            validation.remaining_path_length
                        );

                        publish_status("PLAN_REFRESH_LATE_ACTIVE_PATH_SAFE");
                    }

                    // The planner is late and the remaining path is BLOCKED or cannot be     //
                    // proven SAFE. Fail closed: invalidate the plan and hold the controller. //
                    else {
                        RCLCPP_ERROR_THROTTLE(
                            get_logger(), *get_clock(), 2000,
                            "Periodic global-plan refresh is late (age %.3f s, limit %.3f s) and "
                            "the remaining active path is %s (reason=%s) on the latest grid; "
                            "holding controller.",
                            plan_age,
                            maximum_plan_age,
                            validation.safety == ActivePathSafety::BLOCKED ?
                                "BLOCKED" : "UNKNOWN",
                            active_path_validation_code_name(validation.code)
                        );

                        // Stop the controller //
                        handle_planning_failure(
                            validation.safety == ActivePathSafety::BLOCKED ?
                                "ACTIVE_PLAN_BLOCKED_REFRESH_LATE" :
                                "ACTIVE_PLAN_SAFETY_UNKNOWN_REFRESH_LATE"
                        );

                        return;
                    }
                } // Old plan has not been refreshed
            
            } // End if current plan is old but we have not receive a new plan yet 

            // While planner is still within its response timeout, a previously accepted   //
            // path may continue if it remains SAFE on the latest grid. Planner delay     //
            // alone does not invalidate that path. If the request exceeds its timeout,   //
            // its eventual result becomes obsolete: normally the active path is stopped  //
            // and planner-restart recovery begins. The only exception is a timed-out     //
            // PERIODIC refresh near the goal, where a freshly proven SAFE same-goal path //
            // may continue.                                                              // 


            // Observe persistent Collision Monitor STOP/SLOWDOWN state. If planner is     //
            // already servicing any request, keep updating the persistence timers but do //
            // not generate another replan event.                                         //
            const std::optional<std::string> collision_reason = collision_monitor_replan_reason(now, !request_in_flight);

            // planner requests are strictly serialized. The in-flight request may be       //
            // periodic, event-driven, goal-driven, or recovery-driven; never start a      //
            // second planner call until the current one finishes or timeout recovery runs. //
            if (request_in_flight)
                return;


            // Persistent Collision Monitor protection requested a new global path.        //
            // Collision Monitor remains responsible for the immediate reactive STOP/SLOW; //
            // this manager only requests a longer-term route replacement.                 //
            if (collision_reason.has_value()) {

                RCLCPP_WARN(
                    get_logger(),
                    "Persistent Collision Monitor protection requested event-driven replanning: %s. "
                    "The reactive filter remains authoritative for immediate stop/slow behavior.",
                    collision_reason->c_str()
                );

                // A persistent STOP also arms the manager-side protective hold so motion   //
                // cannot resume until Collision Monitor is stably CLEAR and the remaining //
                // path has been revalidated as SAFE.                                       //
                if (collision_reason.value() == "COLLISION_MONITOR_STOP") {

                    // Inform also planner //
                    arm_collision_monitor_protective_hold();
                }

                // Planner is free, so request a replacement path for the current goal. //
                request_plan(collision_reason->c_str());

                return;
            } // End if collision monitor

            // Near the goal, keep the already accepted same-goal path instead of issuing  //
            // unnecessary PERIODIC_REPLAN requests. Safety-triggered replanning remains   //
            // active because Collision Monitor and active-path checks were handled above. //
            if (suppress_periodic_replan_for_terminal_approach) {

                RCLCPP_INFO_THROTTLE(
                    get_logger(), *get_clock(), 2000,
                    "Terminal approach: %.3f m from goal is inside (%.3f, %.3f] m; "
                    "suppressing PERIODIC_REPLAN and retaining the accepted path. "
                    "Collision Monitor event replanning remains active.",
                    robot_goal_distance,
                    goal_only_position_tolerance_,
                    terminal_approach_distance_
                );

                return;
            }

            // A valid one-pose plan is already the exact terminal target for this goal.   //
            // Keep its plan ID stable while the controller performs stop/yaw/dwell and    //
            // waits to report completion. Safety- and event-driven replanning has already //
            // been handled above, so only ordinary planner refresh is suppressed here.    //
            if (active_goal_only_plan) {

                RCLCPP_INFO_THROTTLE(
                    get_logger(), *get_clock(), 2000,
                    "Goal-only plan is already active for the current goal; suppressing "
                    "ordinary replanning until controller completion or a safety event."
                );

                return;
            }
            
            // Like an entry point                                                       //
            // We have a goal but no recorded planner-request time. Start/retry planning //
            // immediately rather than waiting for the normal periodic replan interval.  //
            if (!last_request.has_value()) {
                request_plan("INITIAL_RETRY");
                return;
            }


            // Event-driven and safety replanning above remain available even when //
            // ordinary periodic replanning is disabled.                           //
            if (!periodic_replanning_active) {
                return;
            }


            // Normal periodic replanning: once the configured interval has elapsed since //
            // the last planner request, ask planner for a fresh path to the current goal  //
            const double period_sec = 1.0 / replan_rate_hz_;
            if ((now - last_request.value()).seconds() >= period_sec) 
                request_plan("PERIODIC_REPLAN");
        } // End manager tick


        ////////////////
        // Core logic //
        ////////////////
        ////////////////////
        // Planning Logic //
        ////////////////////

        ///////////////////////////////
        // Collision monitor related //
        ///////////////////////////////

        // Publish hold true/false //
        void publish_collision_monitor_protective_hold(bool hold){
            if (!collision_monitor_protective_hold_pub_)
              return;

            std_msgs::msg::Bool message;
            message.data = hold;

            collision_monitor_protective_hold_pub_->publish(message);
        }

        // Controller commands the robot to move //
        bool collision_monitor_input_is_active_locked() const {
            return
                std::abs(latest_collision_monitor_cmd_vel_in_.linear.x) >
                collision_monitor_linear_velocity_epsilon_ ||

                std::abs(latest_collision_monitor_cmd_vel_in_.linear.y) >
                collision_monitor_linear_velocity_epsilon_ ||

                std::abs(latest_collision_monitor_cmd_vel_in_.angular.z) >
                collision_monitor_angular_velocity_epsilon_;
        }

        // Collision Monitor commands the robot to stop //
        bool collision_monitor_output_is_stopped_locked() const {
            return
                std::abs(latest_collision_monitor_cmd_vel_out_.linear.x) <=
                collision_monitor_linear_velocity_epsilon_ &&

                std::abs(latest_collision_monitor_cmd_vel_out_.linear.y) <=
                collision_monitor_linear_velocity_epsilon_ &&

                std::abs(latest_collision_monitor_cmd_vel_out_.angular.z) <=
                collision_monitor_angular_velocity_epsilon_;
        }

        // Clear collision_monitor timers //
        void reset_collision_monitor_replan_state_locked(bool reset_rate_limit) {
            collision_monitor_stop_since_ros_time_.reset();
            collision_monitor_slowdown_since_ros_time_.reset();
            if (reset_rate_limit)
                last_collision_monitor_replan_ros_time_.reset();
        }

        // This function turns ON the extra protective hold after Collision Monitor has already //
        // been stopping the robot persistently.                                                //
        void arm_collision_monitor_protective_hold() {
            if (!collision_monitor_release_gate_enabled_)
                return;

            bool newly_armed = false;

            {
                std::lock_guard<std::mutex> lock(state_mutex_);

                if (!collision_monitor_protective_hold_active_) {
                    collision_monitor_protective_hold_active_ = true;
                    collision_monitor_release_clear_since_ros_time_.reset(); // Not clear
                    newly_armed = true;
                }

            } // End lock

            // Publish hold //
            publish_collision_monitor_protective_hold(true);
            if (newly_armed) {
                RCLCPP_WARN(
                    get_logger(),
                    "Protective hold ARMED after persistent Collision Monitor STOP. "
                    "The active path is retained, but downstream cmd_vel release is blocked "
                    "until CLEAR dwell plus latest-grid path revalidation succeeds."
                );
            }
        } // End arm_collision_monitor_protective_hold

        // Based on in vs out vels what effect do we have //
        // NOTE: caller should lock the state!            //
        CollisionMonitorEffect collision_monitor_effect_locked(const rclcpp::Time& now) const {

            // Vels not available //
            if (!last_collision_monitor_cmd_vel_in_ros_time_.has_value() ||
                !last_collision_monitor_cmd_vel_out_ros_time_.has_value()
               )
                return CollisionMonitorEffect::UNKNOWN;


            const double input_age = (now - last_collision_monitor_cmd_vel_in_ros_time_.value()).seconds();
            const double output_age = (now - last_collision_monitor_cmd_vel_out_ros_time_.value()).seconds();

            // Difference in time //
            const double pair_skew = std::abs((last_collision_monitor_cmd_vel_in_ros_time_.value() -
                                               last_collision_monitor_cmd_vel_out_ros_time_.value()
                                              ).seconds()
                                             );

            // Problem with time //
            if (!std::isfinite(input_age) || !std::isfinite(output_age) ||
                !std::isfinite(pair_skew) || input_age < 0.0 || output_age < 0.0 ||
                input_age > collision_monitor_feedback_max_age_sec_ ||
                output_age > collision_monitor_feedback_max_age_sec_ ||
                pair_skew > collision_monitor_pair_max_skew_sec_
               )
                return CollisionMonitorEffect::UNKNOWN;

            // Malformed velocity feedback is never evidence that Collision Monitor is CLEAR. //
            if (
                !navigation_demo::math::planar_twist_has_finite_components(
                    latest_collision_monitor_cmd_vel_in_) ||
                !navigation_demo::math::planar_twist_has_finite_components(
                    latest_collision_monitor_cmd_vel_out_)
               )
                return CollisionMonitorEffect::UNKNOWN;

            // Robot is not moving by the controller //
            if (!collision_monitor_input_is_active_locked())
                return CollisionMonitorEffect::CLEAR;

            // Collision monitor says to stop //
            if (collision_monitor_output_is_stopped_locked()) {
              return CollisionMonitorEffect::STOP;
            }

            // Detect slowdown //
            const double input_norm_squared =
              latest_collision_monitor_cmd_vel_in_.linear.x *
              latest_collision_monitor_cmd_vel_in_.linear.x +

              latest_collision_monitor_cmd_vel_in_.linear.y *
              latest_collision_monitor_cmd_vel_in_.linear.y +

              latest_collision_monitor_cmd_vel_in_.angular.z *
              latest_collision_monitor_cmd_vel_in_.angular.z;

            const double output_norm_squared =
              latest_collision_monitor_cmd_vel_out_.linear.x *
              latest_collision_monitor_cmd_vel_out_.linear.x +

              latest_collision_monitor_cmd_vel_out_.linear.y *
              latest_collision_monitor_cmd_vel_out_.linear.y +

              latest_collision_monitor_cmd_vel_out_.angular.z *
              latest_collision_monitor_cmd_vel_out_.angular.z;

            const double slowdown_ratio_squared =
              collision_monitor_slowdown_ratio_threshold_ *
              collision_monitor_slowdown_ratio_threshold_;

            if (std::isfinite(input_norm_squared) && std::isfinite(output_norm_squared) &&
                input_norm_squared > 0.0 &&
                output_norm_squared < slowdown_ratio_squared * input_norm_squared)

                return CollisionMonitorEffect::SLOWDOWN;
            else
                return CollisionMonitorEffect::CLEAR;
        } // End of collision_monitor_effect_locked

        // Release-side state machine for collision monitor //
        void update_collision_monitor_protective_release(const rclcpp::Time& now) {
            if (!collision_monitor_release_gate_enabled_) {
                publish_collision_monitor_protective_hold(false);
                return;
            } // Inactive

            bool hold_active = false;
            bool should_revalidate = false;

            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                hold_active = collision_monitor_protective_hold_active_; // Current state

                // No current hold //
                if (!hold_active) {
                    collision_monitor_release_clear_since_ros_time_.reset();
                }

                // Hold exists, but there is no executable mission anymore //
                else if (!have_goal_ || !active_plan_valid_) {
                    collision_monitor_protective_hold_active_ = false;
                    collision_monitor_release_clear_since_ros_time_.reset();
                    hold_active = false;
                }

                // Hold exists + valid active mission //
                else {
                    const CollisionMonitorEffect effect = collision_monitor_effect_locked(now);
                    if (effect != CollisionMonitorEffect::CLEAR) {
                        collision_monitor_release_clear_since_ros_time_.reset();
                    } // Not CLEAR

                    // CLEAR and time is not running -> update time //
                    else if (!collision_monitor_release_clear_since_ros_time_.has_value()) {
                        collision_monitor_release_clear_since_ros_time_ = now;
                    }

                    // CLEAR and time is running. Find time passed
                    else {
                        const double clear_for = (now - collision_monitor_release_clear_since_ros_time_.value()).seconds();

                        // CLEAR enough -> check the path //
                        should_revalidate = std::isfinite(clear_for) && clear_for >= 0.0 &&
                                            clear_for >= collision_monitor_release_clear_dwell_sec_;
                    }
                }
            } // End lock

            // Perform path revalidation //
            if (hold_active && should_revalidate) {
                const ReadinessResult readiness = planning_inputs_ready();

                ActivePathValidationResult validation;
                bool released = false;

                // Collision check //
                if (readiness.ready) {

                    // Before RELEASE prove that we are still safe //
                    validation = validate_remaining_active_path_on_latest_grid();

                    if (validation.safety == ActivePathSafety::SAFE) {
                        // The TF/grid/path sweep above may take a non-trivial amount of time.
                        // Use a fresh timestamp for the final release proof so Collision Monitor
                        // feedback freshness and CLEAR dwell are evaluated at the actual moment
                        // motion would be released, not at the beginning of manager_tick().
                        const rclcpp::Time release_check_time = this->now();

                        // Recheck the clear condition under the state mutex after the relatively
                        // expensive TF/grid sweep. A concurrent STOP sample must win.
                        {
                            std::lock_guard<std::mutex> lock(state_mutex_);

                            // Nothing important has changed //
                            if (
                                collision_monitor_protective_hold_active_ && have_goal_ && active_plan_valid_ &&
                                latest_grid_map_ == validation.validated_grid && active_plan_id_ == validation.validated_plan_id &&
                                collision_monitor_effect_locked(release_check_time) == CollisionMonitorEffect::CLEAR &&
                                collision_monitor_release_clear_since_ros_time_.has_value())
                            {
                                const double clear_for =
                                    (release_check_time -
                                     collision_monitor_release_clear_since_ros_time_.value()).seconds();

                                if (
                                    std::isfinite(clear_for) && clear_for >= 0.0 &&
                                    clear_for >= collision_monitor_release_clear_dwell_sec_)
                                {
                                    collision_monitor_protective_hold_active_ = false;
                                    collision_monitor_release_clear_since_ros_time_.reset();
                                    released = true;
                                } // Is robot still clear
                            } // End if nothing important changed
                        }
                    } // End if path is safe
                } // End if readiness


                if (released) {
                    RCLCPP_INFO(
                        get_logger(),
                        "Protective hold RELEASED: Collision Monitor stayed CLEAR for at least "
                        "%.2f s and the remaining active path is SAFE on the latest fresh grid. "
                        "The downstream release limiter may now restore velocity with bounded "
                        "acceleration.",
                        collision_monitor_release_clear_dwell_sec_
                    );

                }
                else {
                    RCLCPP_WARN_THROTTLE(
                        get_logger(), *get_clock(), 2000,
                        "Protective hold remains ACTIVE after Collision Monitor clear dwell: "
                        "planning inputs are %s and remaining active path safety is %s (reason=%s). "
                        "Waiting for a safe grid state or an accepted replacement path.",
                        readiness.ready ? "fresh" : readiness.status.c_str(),
                        validation.safety == ActivePathSafety::SAFE ? "SAFE" :
                        (validation.safety == ActivePathSafety::BLOCKED ? "BLOCKED" : "UNKNOWN"),
                        readiness.ready ? active_path_validation_code_name(validation.code) : "NOT_EVALUATED"
                    );
                }
            } // End if path revalidation

            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                hold_active = collision_monitor_protective_hold_active_;
            }

            // Republish hold state //
            publish_collision_monitor_protective_hold(hold_active);

        } // end of update_collision_monitor_protective_release

        // If this func returns non empty string -> replan and get the reason also //
        std::optional<std::string> collision_monitor_replan_reason(const rclcpp::Time & now, bool allow_event) {
            if (!collision_monitor_replanning_enabled_)
                return std::nullopt;

            std::lock_guard<std::mutex> lock(state_mutex_);

            // No replan //
            if (!have_goal_ || !active_plan_valid_) {
                reset_collision_monitor_replan_state_locked(false);
                return std::nullopt;
            }

            // Current state //
            const CollisionMonitorEffect effect = collision_monitor_effect_locked(now);
            if (effect == CollisionMonitorEffect::STOP) {
                collision_monitor_slowdown_since_ros_time_.reset();

                // Start stopping //
                if (!collision_monitor_stop_since_ros_time_.has_value()) {
                    collision_monitor_stop_since_ros_time_ = now;
                    return std::nullopt;
                }

                // Should continue stopping more //
                const double persistent_for = (now - collision_monitor_stop_since_ros_time_.value()).seconds();
                if (!std::isfinite(persistent_for) || persistent_for < 0.0 ||
                    persistent_for < collision_monitor_stop_replan_delay_sec_
                   )
                return std::nullopt;

            } // End if STOP condition

            // SLOWDOWN condition
            else if (
                     effect == CollisionMonitorEffect::SLOWDOWN &&
                     collision_monitor_slowdown_replanning_enabled_) {

                collision_monitor_stop_since_ros_time_.reset();

                // Start SLOWDOWN //
                if (!collision_monitor_slowdown_since_ros_time_.has_value()) {
                    collision_monitor_slowdown_since_ros_time_ = now;
                    return std::nullopt;
                }

                // Continue slowing down //
                const double persistent_for = (now - collision_monitor_slowdown_since_ros_time_.value()).seconds();
                if (
                    !std::isfinite(persistent_for) || persistent_for < 0.0 ||
                    persistent_for < collision_monitor_slowdown_replan_delay_sec_
                   )
                    return std::nullopt;
            } // End if SLOWDOWN condition

            else {
                reset_collision_monitor_replan_state_locked(false);
                return std::nullopt;
            }

            // While a path planner service call is already in flight, keep accumulating the //
            // STOP/SLOWDOWN persistence duration but do not attempt an overlapping          //
            // request                                                                       //
            if (!allow_event)
                return std::nullopt;

            // Wait a bit more. Wait limiter //
            if (last_collision_monitor_replan_ros_time_.has_value()) {
                const double since_last_event = (now - last_collision_monitor_replan_ros_time_.value()).seconds();
                if (!std::isfinite(since_last_event) || since_last_event < 0.0 ||
                    since_last_event < collision_monitor_replan_min_interval_sec_
                   )

                return std::nullopt;
            }

            // Ask replan //
            last_collision_monitor_replan_ros_time_ = now;
            if (effect == CollisionMonitorEffect::STOP)
                return std::string("COLLISION_MONITOR_STOP");
            else
                return std::string("COLLISION_MONITOR_SLOWDOWN");
        } // End collision_monitor_replan_reason

        ///////////////////////////////
        // Collision monitor related //
        ///////////////////////////////

        //////////
        // Vars //
        //////////

        //////////////////////
        // Topics / service //
        //////////////////////

        std::string mission_goal_topic_;
        std::string cancel_topic_;
        std::string controller_completion_topic_;
        std::string terminal_replan_request_topic_;
        std::string general_replan_request_topic_;

        std::string planner_service_;

        std::string global_plan_topic_;
        std::string global_path_visualization_topic_;
        std::string status_topic_;

        ///////////////////////
        // Frames / TF input //
        ///////////////////////

        std::string global_frame_;
        std::string robot_frame_;
        double robot_tf_max_age_sec_{0.50};

        ////////////////////////
        // Occupancy grid map //
        ////////////////////////

        bool require_grid_map_{true};
        std::string grid_map_topic_;
        bool grid_map_is_dynamic_{true};
        double grid_map_max_age_sec_{2.5};

        /////////////////////////
        // Periodic replanning //
        /////////////////////////

        // Main coordinator/supervision loop rate; independent of planner replan cadence. //
        double manager_tick_rate_hz_{5.0};

        bool periodic_replanning_{true};
        double replan_rate_hz_{0.5};

        // Suppress only ordinary periodic replanning near the goal. //
        bool terminal_approach_periodic_replan_suppression_enabled_{true};
        double terminal_approach_distance_{0.30};

        /////////////////////////////
        // Active-path monitoring //
        /////////////////////////////

        bool grid_path_replanning_enabled_{true};
        double grid_path_validation_rate_hz_{1.0};

        bool enable_grid_path_collision_check_{true};

        // If enabled, normal planner candidates must pass a latest-grid footprint sweep //
        // before they become active or are published to the controller.                //
        bool candidate_path_grid_admission_check_enabled_{true};

        int grid_collision_occupancy_threshold_{50};
        bool grid_unknown_is_obstacle_{true};

        // Maximum translation / rotation between footprint collision samples. //
        double collision_check_max_translation_step_{0.025};
        double collision_check_max_rotation_step_{0.05};

        /////////////////////////
        // Collision footprint //
        /////////////////////////

        double collision_footprint_front_{0.550};
        double collision_footprint_rear_{0.660};
        double collision_footprint_half_width_{0.405};

        ///////////////////////////
        // Planner timeout / path //
        ///////////////////////////

        double planner_response_timeout_sec_{2.0};

        // Maximum number of automatic retries after the initial planner attempt. //
        int max_planning_retries_{3};

        int minimum_path_poses_{2};
        bool allow_goal_only_plan_{true};

        // Robot is close enough to use the exact goal as a one-pose plan. //
        double goal_only_position_tolerance_{0.10};

        // Maximum allowed connection from the penultimate waypoint to the goal. //
        double terminal_goal_connection_max_distance_{0.075};

        // Remove the planner's synthetic exact-goal XY chord after validating it. //
        bool remove_appended_exact_goal_{true};

        // Reject planner paths containing excessively long waypoint gaps. //
        double maximum_path_segment_length_{0.50};

        /////////////////////////////
        // New-plan admission gate //
        /////////////////////////////

        // Robot must remain close enough to the candidate path before switching to it. //
        double plan_admission_max_path_deviation_{0.50};

        // Only search this initial path distance when admitting a newly returned plan. //
        double plan_admission_initial_projection_max_s_{1.00};

        // Keep active-path projection near the manager's previously accepted path progress. //
        bool active_path_progress_tracking_enabled_{true};
        double active_path_progress_backward_tolerance_m_{0.20};
        double active_path_progress_max_forward_jump_m_{1.00};

        //////////////////////////////
        // Near-goal path retention //
        //////////////////////////////

        // Limits for retaining the old same-goal path after a near-goal NO_PATH result. //
        double near_goal_retained_path_max_deviation_{0.15};
        double near_goal_retained_path_max_remaining_s_{0.75};

        /////////////////////////////
        // Goal endpoint matching //
        ////////////////////////////

        double plan_goal_match_position_tolerance_{0.01};
        double plan_goal_match_yaw_tolerance_{0.02};


        //////////////////////////////////
        // Collision Monitor replanning //
        //////////////////////////////////

        bool collision_monitor_replanning_enabled_{true};

        std::string collision_monitor_cmd_vel_in_topic_;
        std::string collision_monitor_cmd_vel_out_topic_;

        // STOP must persist before it becomes a global-replan event. //
        double collision_monitor_stop_replan_delay_sec_{0.30};

        // Minimum time between Collision-Monitor-triggered planner requests. //
        double collision_monitor_replan_min_interval_sec_{1.0};

        // Freshness and synchronization requirements for cmd_vel in/out evidence. //
        double collision_monitor_feedback_max_age_sec_{0.30};
        double collision_monitor_pair_max_skew_sec_{0.10};

        // Velocities below these values are treated as effectively zero. //
        double collision_monitor_linear_velocity_epsilon_{0.01};
        double collision_monitor_angular_velocity_epsilon_{0.005};

        // Optional persistent-SLOWDOWN-triggered replanning. //
        bool collision_monitor_slowdown_replanning_enabled_{false};
        double collision_monitor_slowdown_replan_delay_sec_{0.75};
        double collision_monitor_slowdown_ratio_threshold_{0.95};

        //////////////////////////////////////
        // Collision Monitor release safety //
        //////////////////////////////////////

        // Keep downstream velocity held after a persistent STOP until release is safe. //
        bool collision_monitor_release_gate_enabled_{true};
        double collision_monitor_release_clear_dwell_sec_{0.30};
        std::string collision_monitor_protective_hold_topic_;

        /////////////////////////////////////
        // Collision Monitor runtime state //
        /////////////////////////////////////

        geometry_msgs::msg::Twist latest_collision_monitor_cmd_vel_in_;
        geometry_msgs::msg::Twist latest_collision_monitor_cmd_vel_out_;

        std::optional<rclcpp::Time> last_collision_monitor_cmd_vel_in_ros_time_;
        std::optional<rclcpp::Time> last_collision_monitor_cmd_vel_out_ros_time_;

        // Since when has Collision Monitor continuously applied STOP / SLOWDOWN? //
        std::optional<rclcpp::Time> collision_monitor_stop_since_ros_time_;
        std::optional<rclcpp::Time> collision_monitor_slowdown_since_ros_time_;

        // Last time Collision Monitor was allowed to trigger a planner request. //
        std::optional<rclcpp::Time> last_collision_monitor_replan_ros_time_;

        // Manager-side latch preventing premature velocity release after STOP. //
        bool collision_monitor_protective_hold_active_{false};

        // Start of the current continuous CLEAR period while the hold is active. //
        std::optional<rclcpp::Time> collision_monitor_release_clear_since_ros_time_;

        //////////////////////////
        // Shared-state locking //
        //////////////////////////

        mutable std::mutex state_mutex_;

        ///////////////////
        // Mission state //
        ///////////////////

        geometry_msgs::msg::PoseStamped active_goal_;
        bool have_goal_{false};

        std::uint64_t goal_generation_{0};

        // Unique manager process/session ID used by the controller handshake. //
        const std::uint64_t session_id_;

        // Monotonically increasing published plan generation. //
        std::uint64_t plan_id_{0};

        ///////////////////////
        // Active plan state //
        ///////////////////////

        bool active_plan_valid_{false};

        std::optional<std::uint64_t> active_plan_id_;
        std::optional<std::uint64_t> active_plan_goal_generation_;
        std::optional<std::uint64_t> active_plan_validated_grid_revision_;

        // Monotonic distance along the currently executable normal path. It is seeded //
        // from candidate admission and advanced only by SAFE active-path validations. //
        std::optional<double> active_plan_progress_s_;

        nav_msgs::msg::Path active_plan_path_;

        // Time at which the currently accepted plan became active. //
        std::optional<rclcpp::Time> last_plan_ros_time_;

        /////////////////////////////
        // Planner request tracking //
        /////////////////////////////

        // One-time startup readiness latch. The process starts immediately so the
        // constructor can invalidate any stale controller plan, but normal manager
        // work is gated until grid + TF + planner service are ready.
        bool startup_ready_{false};

        bool request_in_flight_{false};

        // Changes whenever outstanding planner work must no longer be accepted. //
        std::uint64_t request_token_{0};

        std::optional<std::int64_t> in_flight_request_id_;
        std::optional<std::uint64_t> in_flight_request_token_;
        std::optional<PlanRequestReason> in_flight_request_reason_;
        std::optional<std::uint64_t> in_flight_goal_generation_;

        bool in_flight_result_obsolete_{false};
        bool in_flight_timeout_reported_{false};

        std::optional<rclcpp::Time> request_start_ros_time_;
        std::optional<rclcpp::Time> last_request_ros_time_;

        // Consecutive automatic retries for the current mission goal. //
        int planning_retry_count_{0};
        bool planning_retry_limit_reached_{false};

        //////////////////////////////
        // Planner restart recovery //
        //////////////////////////////

        // After detaching a timed-out request, block new work until the service //
        // has been observed to disappear and return.                            //
        bool planner_restart_required_{false};
        bool planner_restart_unavailable_seen_{false};

        std::optional<PlanRequestReason> planner_restart_origin_reason_;
        std::optional<std::uint64_t> planner_restart_origin_goal_generation_;

        //////////////////////////
        // Occupancy-grid state //
        //////////////////////////

        bool have_grid_map_{false};

        nav_msgs::msg::OccupancyGrid::SharedPtr latest_grid_map_;
        std::optional<rclcpp::Time> last_grid_map_ros_time_;

        // Local revision increments whenever a new valid grid is accepted. //
        std::uint64_t latest_grid_revision_{0};

        // Steady time is used only for rate-limiting active-path validation. //
        std::optional<std::chrono::steady_clock::time_point> last_grid_path_validation_steady_time_;
        
        // Previous manager callback start time used to measure the actual tick rate. //
        std::optional<std::chrono::steady_clock::time_point> last_manager_tick_steady_time_;
    
        //////////////////
        // Status state //
        //////////////////

        std::string last_status_;

        ///////////////////
        // Subscriptions //
        ///////////////////

        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
        rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr cancel_sub_;

        rclcpp::Subscription<navigation_demo::msg::ControllerCompletion>::SharedPtr controller_completion_sub_;
        rclcpp::Subscription<std_msgs::msg::UInt64>::SharedPtr terminal_replan_request_sub_;
        rclcpp::Subscription<std_msgs::msg::UInt64>::SharedPtr general_replan_request_sub_;

        rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_map_sub_;

        rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr collision_monitor_cmd_vel_in_sub_;

        rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr collision_monitor_cmd_vel_out_sub_;

        ////////////////
        // Publishers //
        ////////////////

        rclcpp::Publisher<navigation_demo::msg::GlobalPlan>::SharedPtr global_plan_pub_;
        rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_visualization_pub_;
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;

        rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr collision_monitor_protective_hold_pub_;

        /////////////////////
        // Planner / timer //
        /////////////////////

        rclcpp::Client<mrpt_nav_interfaces::srv::MakePlanTo>::SharedPtr planner_client_;
        rclcpp::TimerBase::SharedPtr manager_timer_;

        /////////////
        // TF2 API //
        /////////////

        std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
        
}; // End class GlobalPlanManager 

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<GlobalPlanManager>());
    }
    catch (const std::exception & ex) {
        std::cerr << "global_plan_manager fatal error: " << ex.what() << std::endl;
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::shutdown();

    return 0;
}
