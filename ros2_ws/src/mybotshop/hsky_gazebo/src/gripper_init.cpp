#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>

#include "control_msgs/action/gripper_command.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using GripperCommand = control_msgs::action::GripperCommand;
using namespace std::chrono_literals;

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("gripper_init_node");
  int exit_code = 0;
  try {
    const auto action_topic = node->declare_parameter<std::string>(
      "action_topic", "/husky/gripper_controller/gripper_cmd");
    const auto position = node->declare_parameter<double>("position", 0.68);
    auto controller = rclcpp_action::create_client<GripperCommand>(node, action_topic);
    if (!controller->wait_for_action_server(5s)) {
      throw std::runtime_error("Gripper Action Server not available on " + action_topic);
    }

    GripperCommand::Goal command;
    command.command.position = position;
    command.command.max_effort = 0.0;
    RCLCPP_INFO(
      node->get_logger(), "Sending gripper goal: position=%.2f, effort=%.2f",
      command.command.position, command.command.max_effort);
    auto goal_response = controller->async_send_goal(command);
    if (rclcpp::spin_until_future_complete(node, goal_response, 5s) !=
      rclcpp::FutureReturnCode::SUCCESS)
    {
      throw std::runtime_error("Gripper Action Server did not acknowledge the goal");
    }
    const auto accepted_goal = goal_response.get();
    if (!accepted_goal) {
      throw std::runtime_error("Gripper Action Server rejected the goal");
    }

    auto result = controller->async_get_result(accepted_goal);
    if (rclcpp::spin_until_future_complete(node, result, 15s) !=
      rclcpp::FutureReturnCode::SUCCESS)
    {
      if (rclcpp::ok()) {
        auto cancel = controller->async_cancel_goal(accepted_goal);
        rclcpp::spin_until_future_complete(node, cancel, 2s);
      }
      throw std::runtime_error("Gripper did not complete the initialization goal");
    }
    const auto completed = result.get();
    if (completed.code != rclcpp_action::ResultCode::SUCCEEDED) {
      throw std::runtime_error(
              "Gripper initialization failed (Action result code " +
              std::to_string(static_cast<int>(completed.code)) + ")");
    }
    RCLCPP_INFO(node->get_logger(), "Gripper initialization succeeded");
  } catch (const std::exception & error) {
    RCLCPP_ERROR(node->get_logger(), "%s", error.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
