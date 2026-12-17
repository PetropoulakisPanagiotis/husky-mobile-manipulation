#include "navigation_demo/adaptive_pure_pursuit_panel.hpp"

#include <cstdint>
#include <cmath>
#include <exception>
#include <functional>
#include <memory>
#include <string>

#include <QHBoxLayout>
#include <QLabel>
#include <QMetaObject>
#include <QPointer>
#include <QPushButton>
#include <QString>
#include <QTimer>
#include <QVBoxLayout>

#include "pluginlib/class_list_macros.hpp"
#include "std_msgs/msg/float64.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/ros_integration/ros_node_abstraction_iface.hpp"

namespace navigation_demo
{

AdaptivePurePursuitPanel::AdaptivePurePursuitPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto * layout = new QVBoxLayout();
  layout->addWidget(new QLabel(
      "Navigation Controller\n"
      "Start/Stop are controller gates, not an emergency stop.", this));

  controller_backend_label_ = new QLabel("Active controller: Unknown", this);
  layout->addWidget(controller_backend_label_);

  auto * button_row = new QHBoxLayout();
  start_button_ = new QPushButton("Start controller", this);
  stop_button_ = new QPushButton("Stop controller", this);
  button_row->addWidget(start_button_);
  button_row->addWidget(stop_button_);
  layout->addLayout(button_row);

  status_label_ = new QLabel("RViz ROS node not initialized yet", this);
  status_label_->setWordWrap(true);
  layout->addWidget(status_label_);

  controller_enabled_label_ = new QLabel("Controller enabled: unknown", this);
  layout->addWidget(controller_enabled_label_);
  controller_state_label_ = new QLabel("Controller state: unknown", this);
  controller_state_label_->setWordWrap(true);
  layout->addWidget(controller_state_label_);

  layout->addWidget(new QLabel("Goal result (estimated)", this));
  goal_reached_label_ = new QLabel("Goal reached: unknown", this);
  layout->addWidget(goal_reached_label_);
  final_xy_error_label_ = new QLabel("Final XY error: unavailable", this);
  layout->addWidget(final_xy_error_label_);
  final_yaw_error_label_ = new QLabel("Final yaw error: unavailable", this);
  layout->addWidget(final_yaw_error_label_);
  final_yaw_error_label_->setToolTip(
    "Signed goal yaw minus robot yaw at successful completion, in degrees. "
    "This is a localization-based estimate, not independent ground truth.");

  tracking_slowdown_label_ = new QLabel("Tracking slowdown: unknown", this);
  layout->addWidget(tracking_slowdown_label_);
  terminal_recovery_label_ = new QLabel("Terminal recovery: unknown", this);
  layout->addWidget(terminal_recovery_label_);

  tracking_error_label_ = new QLabel("Tracking error: unknown", this);
  layout->addWidget(tracking_error_label_);
  tracking_error_peak_label_ = new QLabel("Peak tracking error (this plan): unknown", this);
  layout->addWidget(tracking_error_peak_label_);
  tracking_error_limit_label_ = new QLabel("Allowed tracking error: unknown", this);
  layout->addWidget(tracking_error_limit_label_);
  tracking_yaw_error_label_ = new QLabel("Path yaw error: unknown", this);
  tracking_yaw_error_label_->setToolTip(
    "Signed planned body yaw minus robot yaw at the accepted XY projection. "
    "Pure Pursuit reports it for diagnostics; nonlinear tracking uses the planned "
    "yaw in steering feedback. Positive means planned yaw is counterclockwise of the robot.");
  layout->addWidget(tracking_yaw_error_label_);
  tracking_yaw_error_peak_label_ = new QLabel("Peak absolute path yaw error (this plan): unknown", this);
  layout->addWidget(tracking_yaw_error_peak_label_);

  setLayout(layout);

  connect(start_button_, &QPushButton::clicked, this, &AdaptivePurePursuitPanel::on_start_clicked);
  connect(stop_button_, &QPushButton::clicked, this, &AdaptivePurePursuitPanel::on_stop_clicked);
}

void AdaptivePurePursuitPanel::onInitialize()
{
  const auto node_abstraction = getDisplayContext()->getRosNodeAbstraction().lock();
  if (!node_abstraction) {
    set_status("Failed to access the RViz ROS node");
    start_button_->setEnabled(false);
    stop_button_->setEnabled(false);
    return;
  }

  node_ = node_abstraction->get_raw_node();
  if (!node_) {
    set_status("RViz returned an invalid ROS node");
    start_button_->setEnabled(false);
    stop_button_->setEnabled(false);
    return;
  }

  refresh_state_subscriptions();
  set_status("Ready. Controller status and tracking diagnostics are shown below.");
}

void AdaptivePurePursuitPanel::on_start_clicked()
{
  call_trigger_service("start", "START");
}

void AdaptivePurePursuitPanel::on_stop_clicked()
{
  call_trigger_service("stop", "STOP");
}

void AdaptivePurePursuitPanel::refresh_state_subscriptions()
{
  if (!node_) {
    return;
  }

  // Invalidate stale queued callbacks if subscriptions are reinitialized.
  const std::uint64_t subscription_serial = ++subscription_serial_;
  latest_completion_session_id_.reset();
  latest_completion_plan_id_.reset();
  state_subscription_.reset();
  completion_subscription_.reset();
  backend_subscription_.reset();
  enabled_subscription_.reset();
  tracking_slowdown_subscription_.reset();
  terminal_recovery_subscription_.reset();
  tracking_error_subscription_.reset();
  tracking_error_peak_subscription_.reset();
  tracking_error_limit_subscription_.reset();
  tracking_yaw_error_subscription_.reset();
  tracking_yaw_error_peak_subscription_.reset();

  controller_backend_label_->setText("Active controller: Unknown");
  controller_enabled_label_->setText("Controller enabled: waiting for status");
  controller_state_label_->setText(
    "Controller state: waiting for status");
  goal_reached_label_->setText("Goal reached: waiting for status");
  final_xy_error_label_->setText("Final XY error: unavailable");
  final_yaw_error_label_->setText("Final yaw error: unavailable");
  tracking_slowdown_label_->setText(
    "Tracking slowdown: waiting for status");
  terminal_recovery_label_->setText(
    "Terminal recovery: waiting for status");
  tracking_error_label_->setText(
    "Tracking error: waiting for status");
  tracking_error_peak_label_->setText(
    "Peak tracking error (this plan): waiting for status");
  tracking_error_limit_label_->setText(
    "Allowed tracking error: waiting for status");
  tracking_yaw_error_label_->setText(
    "Path yaw error: waiting for status");
  tracking_yaw_error_peak_label_->setText(
    "Peak absolute path yaw error (this plan): waiting for status");

  try {
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    QPointer<AdaptivePurePursuitPanel> self(this);
    backend_subscription_ = node_->create_subscription<std_msgs::msg::String>(
      "navigation_controller/backend", qos,
      [self, subscription_serial](std_msgs::msg::String::ConstSharedPtr message) {
        if (!self) { return; }
        const QString backend = QString::fromStdString(message->data);
        QMetaObject::invokeMethod(
          self.data(),
          [self, subscription_serial, backend]() {
            if (!self || self->subscription_serial_ != subscription_serial) { return; }
            QString display = "Unknown";
            if (backend == "adaptive_pure_pursuit") {
              display = "Adaptive Pure Pursuit";
            } else if (backend == "nonlinear_pose") {
              display = "Nonlinear Pose Tracking";
            } else if (!backend.trimmed().isEmpty()) {
              display = "Unknown (" + backend + ")";
            }
            self->controller_backend_label_->setText("Active controller: " + display);
          },
          Qt::QueuedConnection);
      });

    enabled_subscription_ = node_->create_subscription<std_msgs::msg::Bool>(
      "navigation_controller/enabled",
      qos,
      [self, subscription_serial](std_msgs::msg::Bool::ConstSharedPtr message) {
        if (!self) {
          return;
        }
        const bool enabled = message->data;
        QMetaObject::invokeMethod(
          self.data(),
          [self, subscription_serial, enabled]() {
            if (!self || self->subscription_serial_ != subscription_serial) {
              return;
            }
            self->controller_enabled_label_->setText(
              enabled ? "Controller enabled: TRUE" : "Controller enabled: FALSE");
          },
          Qt::QueuedConnection);
      });

    state_subscription_ = node_->create_subscription<std_msgs::msg::String>(
      "navigation_controller/state",
      qos,
      [self, subscription_serial](std_msgs::msg::String::ConstSharedPtr message) {
        if (!self) {
          return;
        }
        const QString state = QString::fromStdString(message->data);
        QMetaObject::invokeMethod(
          self.data(),
          [self, subscription_serial, state]() {
            if (!self || self->subscription_serial_ != subscription_serial) {
              return;
            }
            self->controller_state_label_->setText("Controller state: " + state);
          },
          Qt::QueuedConnection);
      });

    completion_subscription_ = node_->create_subscription<navigation_demo::msg::ControllerCompletion>(
      "navigation_controller/completion", qos,
      [self, subscription_serial](
        navigation_demo::msg::ControllerCompletion::ConstSharedPtr message) {
        if (!self) { return; }
        const std::uint64_t session_id = message->session_id;
        const std::uint64_t plan_id = message->plan_id;
        const bool reached = message->goal_reached;
        const bool valid = message->final_error_valid;
        const double xy_m = message->xy_error_m;
        const double yaw_rad = message->yaw_error_rad;
        QMetaObject::invokeMethod(
          self.data(),
          [self, subscription_serial, session_id, plan_id, reached, valid, xy_m, yaw_rad]() {
            if (!self || self->subscription_serial_ != subscription_serial) { return; }
            if (self->latest_completion_session_id_ == session_id &&
              self->latest_completion_plan_id_.has_value() &&
              plan_id < self->latest_completion_plan_id_.value()) {
              return;  // A superseded plan must not overwrite the new goal result.
            }
            self->latest_completion_session_id_ = session_id;
            self->latest_completion_plan_id_ = plan_id;
            if (!reached) {
              // A new plan/invalidated completion must clear the previous result.
              self->goal_reached_label_->setText("Goal reached: NO");
              self->final_xy_error_label_->setText("Final XY error: unavailable");
              self->final_yaw_error_label_->setText("Final yaw error: unavailable");
              return;
            }
            const bool valid_error = session_id != 0 && plan_id != 0 &&
              valid && std::isfinite(xy_m) && xy_m >= 0.0 &&
              std::isfinite(yaw_rad) &&
              std::abs(yaw_rad) <= 3.14159265358979323846;
            if (!valid_error) {
              // Never display a successful estimate without finite evidence.
              self->goal_reached_label_->setText("Goal reached: REPORTED (error unavailable)");
              self->final_xy_error_label_->setText("Final XY error: unavailable");
              self->final_yaw_error_label_->setText("Final yaw error: unavailable");
              return;
            }
            self->goal_reached_label_->setText("Goal reached: YES");
            self->final_xy_error_label_->setText(
              QString("Final XY error: %1 cm").arg(xy_m * 100.0, 0, 'f', 2));
            const double degrees = yaw_rad * (180.0 / 3.14159265358979323846);
            self->final_yaw_error_label_->setText(
              QString("Final yaw error: %1%2 deg (signed)")
                .arg(degrees >= 0.0 ? "+" : "")
                .arg(degrees, 0, 'f', 2));
          }, Qt::QueuedConnection);
      });

    tracking_slowdown_subscription_ = node_->create_subscription<std_msgs::msg::Bool>(
      "navigation_controller/tracking_slowdown_active",
      qos,
      [self, subscription_serial](std_msgs::msg::Bool::ConstSharedPtr message) {
        if (!self) {
          return;
        }
        const bool active = message->data;
        QMetaObject::invokeMethod(
          self.data(),
          [self, subscription_serial, active]() {
            if (!self || self->subscription_serial_ != subscription_serial) {
              return;
            }
            self->tracking_slowdown_label_->setText(
              active ? "Tracking slowdown: ACTIVE" : "Tracking slowdown: inactive");
          },
          Qt::QueuedConnection);
      });

    terminal_recovery_subscription_ = node_->create_subscription<std_msgs::msg::String>(
      "navigation_controller/terminal_recovery_status",
      qos,
      [self, subscription_serial](std_msgs::msg::String::ConstSharedPtr message) {
        if (!self) {
          return;
        }
        const QString status = QString::fromStdString(message->data);
        QMetaObject::invokeMethod(
          self.data(),
          [self, subscription_serial, status]() {
            if (!self || self->subscription_serial_ != subscription_serial) {
              return;
            }

            QString display = status;
            if (status == "IDLE") {
              display = "idle";
            } else if (status == "ACTIVE_FORWARD") {
              display = "ACTIVE (forward)";
            } else if (status == "ACTIVE_REVERSE") {
              display = "ACTIVE (reverse)";
            } else if (status == "REPLAN_REQUIRED") {
              display = "REPLAN REQUIRED";
            }

            self->terminal_recovery_label_->setText(
              "Terminal recovery: " + display);
          },
          Qt::QueuedConnection);
      });

    tracking_error_subscription_ = node_->create_subscription<std_msgs::msg::Float64>(
      "navigation_controller/tracking_error",
      qos,
      [self, subscription_serial](std_msgs::msg::Float64::ConstSharedPtr message) {
        if (!self) {
          return;
        }
        const double value = message->data;
        QMetaObject::invokeMethod(
          self.data(),
          [self, subscription_serial, value]() {
            if (!self || self->subscription_serial_ != subscription_serial) {
              return;
            }
            self->tracking_error_label_->setText(
              std::isfinite(value) ?
              QString("Tracking error: %1 m").arg(value, 0, 'f', 3) :
              "Tracking error: unavailable");
          },
          Qt::QueuedConnection);
      });

    tracking_error_peak_subscription_ = node_->create_subscription<std_msgs::msg::Float64>(
      "navigation_controller/tracking_error_peak",
      qos,
      [self, subscription_serial](std_msgs::msg::Float64::ConstSharedPtr message) {
        if (!self) {
          return;
        }
        const double value = message->data;
        QMetaObject::invokeMethod(
          self.data(),
          [self, subscription_serial, value]() {
            if (!self || self->subscription_serial_ != subscription_serial) {
              return;
            }
            self->tracking_error_peak_label_->setText(
              std::isfinite(value) ?
              QString("Peak tracking error (this plan): %1 m").arg(value, 0, 'f', 3) :
              "Peak tracking error (this plan): unavailable");
          },
          Qt::QueuedConnection);
      });

    tracking_yaw_error_subscription_ = node_->create_subscription<std_msgs::msg::Float64>(
      "navigation_controller/tracking_yaw_error", qos,
      [self, subscription_serial](std_msgs::msg::Float64::ConstSharedPtr message) {
        if (!self) { return; }
        const double radians = message->data;
        QMetaObject::invokeMethod(
          self.data(),
          [self, subscription_serial, radians]() {
            if (!self || self->subscription_serial_ != subscription_serial) { return; }
            const double degrees = radians * (180.0 / 3.14159265358979323846);
            self->tracking_yaw_error_label_->setText(
              std::isfinite(radians) ?
              QString("Path yaw error: %1 deg (signed)").arg(degrees, 0, 'f', 1) :
              "Path yaw error: unavailable");
          }, Qt::QueuedConnection);
      });

    tracking_yaw_error_peak_subscription_ = node_->create_subscription<std_msgs::msg::Float64>(
      "navigation_controller/tracking_yaw_error_peak", qos,
      [self, subscription_serial](std_msgs::msg::Float64::ConstSharedPtr message) {
        if (!self) { return; }
        const double radians = message->data;
        QMetaObject::invokeMethod(
          self.data(),
          [self, subscription_serial, radians]() {
            if (!self || self->subscription_serial_ != subscription_serial) { return; }
            const double degrees = radians * (180.0 / 3.14159265358979323846);
            self->tracking_yaw_error_peak_label_->setText(
              std::isfinite(radians) ?
              QString("Peak absolute path yaw error (this plan): %1 deg").arg(degrees, 0, 'f', 1) :
              "Peak absolute path yaw error (this plan): unavailable");
          }, Qt::QueuedConnection);
      });

    tracking_error_limit_subscription_ = node_->create_subscription<std_msgs::msg::Float64>(
      "navigation_controller/tracking_error_limit",
      qos,
      [self, subscription_serial](std_msgs::msg::Float64::ConstSharedPtr message) {
        if (!self) {
          return;
        }
        const double value = message->data;
        QMetaObject::invokeMethod(
          self.data(),
          [self, subscription_serial, value]() {
            if (!self || self->subscription_serial_ != subscription_serial) {
              return;
            }
            self->tracking_error_limit_label_->setText(
              std::isfinite(value) ?
              QString("Allowed tracking error: %1 m").arg(value, 0, 'f', 3) :
              "Allowed tracking error: unavailable");
          },
          Qt::QueuedConnection);
      });
  } catch (const std::exception & exception) {
    backend_subscription_.reset();
    state_subscription_.reset();
    completion_subscription_.reset();
    enabled_subscription_.reset();
    tracking_slowdown_subscription_.reset();
    terminal_recovery_subscription_.reset();
    tracking_error_subscription_.reset();
    tracking_error_peak_subscription_.reset();
    tracking_error_limit_subscription_.reset();
    tracking_yaw_error_subscription_.reset();
    tracking_yaw_error_peak_subscription_.reset();
    controller_backend_label_->setText("Active controller: Unknown");
    controller_enabled_label_->setText("Controller enabled: subscription error");
    controller_state_label_->setText("Controller state: subscription error");
    goal_reached_label_->setText("Goal reached: subscription error");
    final_xy_error_label_->setText("Final XY error: unavailable");
    final_yaw_error_label_->setText("Final yaw error: unavailable");
    tracking_slowdown_label_->setText("Tracking slowdown: subscription error");
    terminal_recovery_label_->setText("Terminal recovery: subscription error");
    tracking_error_label_->setText("Tracking error: subscription error");
    tracking_error_peak_label_->setText("Peak tracking error (this plan): subscription error");
    tracking_error_limit_label_->setText("Allowed tracking error: subscription error");
    tracking_yaw_error_label_->setText("Path yaw error: subscription error");
    tracking_yaw_error_peak_label_->setText("Peak absolute path yaw error (this plan): subscription error");
    set_status(
      "Controller state subscription error: " +
      QString::fromStdString(exception.what()));
  }
}

void AdaptivePurePursuitPanel::call_trigger_service(
  const std::string & leaf, const QString & action_text)
{
  if (!node_) {
    set_status("RViz ROS node is unavailable");
    return;
  }
  if (request_in_flight_) {
    if (leaf == "stop" && pending_action_ == "START") {
      // A STOP must remain available while START has an unknown outcome.  This
      // only abandons local response bookkeeping; it cannot cancel execution of
      // the already-sent Trigger request, so the state/enabled subscriptions are
      // the authoritative UI feedback after the STOP is sent.
      abandon_pending_request();
      set_status("STOP superseding a pending START request");
    } else {
      set_status("A controller " + QString::fromStdString(pending_action_) +
        " request is already pending");
      return;
    }
  }

  try {
    auto & client = leaf == "start" ? start_client_ : stop_client_;
    if (!client) {
      client = node_->create_client<Trigger>("navigation_controller/" + leaf);
    }
    const std::string name = client->get_service_name();

    if (!client->service_is_ready()) {
      set_status(
        action_text + " service is not ready: " + QString::fromStdString(name));
      return;
    }

    const std::uint64_t request_serial = ++request_serial_;
    pending_request_serial_ = request_serial;
    set_request_pending(true, action_text.toStdString());
    set_status(action_text + " request sent to " + QString::fromStdString(name));

    auto request = std::make_shared<Trigger::Request>();
    QPointer<AdaptivePurePursuitPanel> self(this);

    const auto pending_request = client->async_send_request(
      request,
      [self, action_text, request_serial](TriggerClient::SharedFuture future) {
        if (!self) {
          return;
        }

        QString text;
        try {
          const auto response = future.get();
          text = action_text + (response->success ? " succeeded: " : " rejected: ") +
            QString::fromStdString(response->message);
        } catch (const std::exception & exception) {
          text =
            action_text + " service error: " + QString::fromStdString(exception.what());
        }

        QMetaObject::invokeMethod(
          self.data(),
          [self, request_serial, text]() {
            if (self) {
              self->finish_request(request_serial, text);
            }
          },
          Qt::QueuedConnection);
      });

    const std::int64_t request_id = pending_request.request_id;
    // The response callback can theoretically complete on another executor
    // thread immediately after async_send_request() returns. Do not resurrect
    // stale pending bookkeeping if that already happened.
    if (request_in_flight_ && pending_request_serial_ == request_serial) {
      pending_client_ = client;
      pending_request_id_ = request_id;
    }
    QTimer::singleShot(
      2000,
      this,
      [self, client, request_id, request_serial, action_text, name]() {
        if (!self || !self->request_in_flight_ ||
          self->pending_request_serial_ != request_serial)
        {
          return;
        }

        // If the request is still pending after the UI timeout, remove it from
        // rclcpp so repeated timeouts cannot accumulate unreplied requests.
        if (!client->remove_pending_request(request_id)) {
          // A response has already been taken; its queued callback owns the UI
          // completion and must not be overwritten by a spurious timeout.
          return;
        }

        self->finish_request(
          request_serial,
          action_text + " response timed out after 2.0 s; controller state is unknown. " +
          (action_text == "START" ?
          "Verify the enabled/state feedback or issue STOP. Service: " :
          "Verify the enabled/state feedback and issue STOP again if needed. Service: ") +
          QString::fromStdString(name));
      });
  } catch (const std::exception & exception) {
    abandon_pending_request();
    set_status(
      action_text + " service setup/request error: " +
      QString::fromStdString(exception.what()));
  }
}

void AdaptivePurePursuitPanel::set_request_pending(
  bool pending, const std::string & action)
{
  request_in_flight_ = pending;
  pending_action_ = pending ? action : "";
  if (start_button_) {
    start_button_->setEnabled(!pending);
  }
  if (stop_button_) {
    // STOP remains available during a pending START because START may already
    // have executed even when its service response has not arrived.
    stop_button_->setEnabled(!pending || pending_action_ == "START");
  }
}

void AdaptivePurePursuitPanel::abandon_pending_request()
{
  if (request_in_flight_ && pending_client_ && pending_request_id_.has_value()) {
    // This removes only client-side response bookkeeping. It does NOT cancel a
    // service callback that the controller may already be executing.
    pending_client_->remove_pending_request(*pending_request_id_);
  }
  pending_client_.reset();
  pending_request_id_.reset();
  pending_request_serial_ = 0;
  set_request_pending(false);
}

void AdaptivePurePursuitPanel::finish_request(
  std::uint64_t request_serial, const QString & text)
{
  if (!request_in_flight_ || pending_request_serial_ != request_serial) {
    return;
  }
  pending_client_.reset();
  pending_request_id_.reset();
  pending_request_serial_ = 0;
  set_request_pending(false);
  set_status(text);
}

void AdaptivePurePursuitPanel::set_status(const QString & text)
{
  if (status_label_) {
    status_label_->setText(text);
  }
}

}  // namespace navigation_demo

PLUGINLIB_EXPORT_CLASS(navigation_demo::AdaptivePurePursuitPanel, rviz_common::Panel)
