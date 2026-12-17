#include <array>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
using namespace std::chrono_literals;

struct Waypoint
{
  int seconds;
  std::array<double, 6> positions;
};

FollowJointTrajectory::Goal make_initial_trajectory(const std::string & pose)
{
  std::vector<Waypoint> waypoints;
  if (pose == "home") {
    waypoints = {{8, {0.0, -1.39626, -0.977384, 0.0, 2.44346, 0.0}}};
  } else if (pose == "slam") {
    waypoints = {
      {5, {0.0, 0.0, -1.57, 0.0, 0.0, 0.0}},
      {10, {0.0, 0.0, -1.57, 0.0, 0.0, 1.57}},
      {15, {0.0, 0.0, -1.57, 0.0, 1.57, 1.57}},
    };
  } else {
    throw std::invalid_argument("initial_pose must be home or slam");
  }

  FollowJointTrajectory::Goal goal;
  goal.trajectory.joint_names = {
    "arm_joint1", "arm_joint2", "arm_joint3", "arm_joint4", "arm_joint5", "arm_joint6"};
  for (const auto & waypoint : waypoints) {
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions.assign(waypoint.positions.begin(), waypoint.positions.end());
    point.velocities.assign(goal.trajectory.joint_names.size(), 0.0);
    point.time_from_start.sec = waypoint.seconds;
    goal.trajectory.points.push_back(point);
  }
  return goal;
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("manipulator_initial_pose");
  try {
    const auto pose = node->declare_parameter<std::string>("initial_pose", "home");
    const auto action_topic = node->declare_parameter<std::string>(
      "action_topic", "arm_traj_controller/follow_joint_trajectory");
    const auto trajectory = make_initial_trajectory(pose);

    auto controller = rclcpp_action::create_client<FollowJointTrajectory>(node, action_topic);
    if (!controller->wait_for_action_server(5s)) {
      throw std::runtime_error("Arm Controller action not available: " + action_topic);
    }

    RCLCPP_INFO(node->get_logger(), "Sending %s pose to %s", pose.c_str(), action_topic.c_str());
    auto goal_response = controller->async_send_goal(trajectory);
    if (rclcpp::spin_until_future_complete(node, goal_response, 5s) !=
      rclcpp::FutureReturnCode::SUCCESS)
    {
      throw std::runtime_error("Arm Controller did not acknowledge the initial pose");
    }
    const auto accepted_goal = goal_response.get();
    if (!accepted_goal) {
      throw std::runtime_error("Arm Controller rejected the initial pose");
    }

    auto result = controller->async_get_result(accepted_goal);
    const auto duration = std::chrono::seconds(trajectory.trajectory.points.back().time_from_start.sec);
    if (rclcpp::spin_until_future_complete(node, result, duration + 10s) !=
      rclcpp::FutureReturnCode::SUCCESS)
    {
      if (rclcpp::ok()) {
        auto cancel = controller->async_cancel_goal(accepted_goal);
        rclcpp::spin_until_future_complete(node, cancel, 2s);
      }
      throw std::runtime_error("Arm Controller did not complete the initial pose");
    }
    const auto completed = result.get();
    if (completed.code != rclcpp_action::ResultCode::SUCCEEDED ||
      completed.result->error_code != FollowJointTrajectory::Result::SUCCESSFUL)
    {
      throw std::runtime_error("Arm Controller failed to reach the initial pose");
    }
    RCLCPP_INFO(node->get_logger(), "Reached %s pose", pose.c_str());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(node->get_logger(), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
