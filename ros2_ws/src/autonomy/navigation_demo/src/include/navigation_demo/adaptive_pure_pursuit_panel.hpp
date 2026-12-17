#ifndef NAVIGATION_DEMO__ADAPTIVE_PURE_PURSUIT_PANEL_HPP_
#define NAVIGATION_DEMO__ADAPTIVE_PURE_PURSUIT_PANEL_HPP_

#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include <QString>

#include "navigation_demo/msg/controller_completion.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rviz_common/panel.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

class QLabel;
class QPushButton;
class QWidget;

namespace navigation_demo
{

class AdaptivePurePursuitPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit AdaptivePurePursuitPanel(QWidget * parent = nullptr);
  void onInitialize() override;

private:
  using Trigger = std_srvs::srv::Trigger;
  using TriggerClient = rclcpp::Client<Trigger>;

  void on_start_clicked();
  void on_stop_clicked();

  void refresh_state_subscriptions();

  void call_trigger_service(
    const std::string & leaf,
    const QString & action_text);

  void set_request_pending(
    bool pending,
    const std::string & action = "");

  void abandon_pending_request();

  void finish_request(
    std::uint64_t request_serial,
    const QString & text);

  void set_status(const QString & text);

  rclcpp::Node::SharedPtr node_;

  QPushButton * start_button_{nullptr};
  QPushButton * stop_button_{nullptr};

  QLabel * status_label_{nullptr};
  QLabel * controller_backend_label_{nullptr};
  QLabel * controller_enabled_label_{nullptr};
  QLabel * controller_state_label_{nullptr};
  QLabel * goal_reached_label_{nullptr};
  QLabel * final_xy_error_label_{nullptr};
  QLabel * final_yaw_error_label_{nullptr};
  QLabel * tracking_slowdown_label_{nullptr};
  QLabel * terminal_recovery_label_{nullptr};
  QLabel * tracking_error_label_{nullptr};
  QLabel * tracking_error_peak_label_{nullptr};
  QLabel * tracking_error_limit_label_{nullptr};
  QLabel * tracking_yaw_error_label_{nullptr};
  QLabel * tracking_yaw_error_peak_label_{nullptr};

  TriggerClient::SharedPtr start_client_;
  TriggerClient::SharedPtr stop_client_;

  rclcpp::Subscription<navigation_demo::msg::ControllerCompletion>::SharedPtr
    completion_subscription_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enabled_subscription_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_subscription_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr backend_subscription_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr tracking_slowdown_subscription_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr terminal_recovery_subscription_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr tracking_error_subscription_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr tracking_error_peak_subscription_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr tracking_error_limit_subscription_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr tracking_yaw_error_subscription_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr tracking_yaw_error_peak_subscription_;

  bool request_in_flight_{false};
  std::string pending_action_;

  TriggerClient::SharedPtr pending_client_;
  std::optional<std::int64_t> pending_request_id_;

  std::uint64_t request_serial_{0};
  std::uint64_t pending_request_serial_{0};
  std::uint64_t subscription_serial_{0};
  // Ignore delayed completion events for older plans in the same manager session.
  std::optional<std::uint64_t> latest_completion_session_id_;
  std::optional<std::uint64_t> latest_completion_plan_id_;
};

}  // namespace navigation_demo

#endif  // NAVIGATION_DEMO__ADAPTIVE_PURE_PURSUIT_PANEL_HPP_
