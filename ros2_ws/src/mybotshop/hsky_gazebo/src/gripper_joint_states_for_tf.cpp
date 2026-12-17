// SPDX-FileCopyrightText: 2026 Husky ROS 2 project contributors
// SPDX-License-Identifier: BSD-3-Clause
#include <algorithm>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <urdf/model.h>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("gripper_joint_states_for_tf");
  urdf::Model model;
  if (!model.initString(node->declare_parameter<std::string>("robot_description"))) {
    throw std::runtime_error("Cannot resolve simulated gripper joint names from robot_description");
  }

  // gz_ros2_control exports measured follower positions under "<joint>_mimic".
  // RSP uses a measured URDF joint in preference to deriving it from the driver joint.
  std::unordered_map<std::string, std::string> measured_names;
  for (const auto & joint : model.joints_) {
    if (joint.second->mimic && joint.second->mimic->joint_name == "gripper_finger_joint") {
      measured_names.emplace(joint.first + "_mimic", joint.first);
    }
  }

  using JointState = sensor_msgs::msg::JointState;
  auto publisher = node->create_publisher<JointState>("platform/rsp_joint_states", 10);
  auto subscription = node->create_subscription<JointState>(
    "platform/joint_states", rclcpp::SensorDataQoS(),
    [publisher, measured_names](JointState::UniquePtr msg) {
      for (auto & name : msg->name) {
        const auto joint = measured_names.find(name);
        if (joint != measured_names.end() &&
          std::find(msg->name.begin(), msg->name.end(), joint->second) == msg->name.end())
        {
          name = joint->second;
        }
      }
      publisher->publish(std::move(msg));
    });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
