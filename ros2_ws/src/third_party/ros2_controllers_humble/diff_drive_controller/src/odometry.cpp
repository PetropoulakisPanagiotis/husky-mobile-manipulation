// Modified for the Husky research workspace relative to ros2_controllers 2.54.1.
// Local changes include support for a configurable wheel-twist estimation window.
// See documentation/third_party_sources.md for provenance.

// Copyright 2020 PAL Robotics S.L.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

/*
 * Author: Enrique Fernández
 */

#include "diff_drive_controller/odometry.hpp"

namespace diff_drive_controller
{
Odometry::Odometry(size_t velocity_rolling_window_size)
: timestamp_(0.0),
  x_(0.0),
  y_(0.0),
  heading_(0.0),
  linear_(0.0),
  angular_(0.0),
  wheel_separation_(0.0),
  left_wheel_radius_(0.0),
  right_wheel_radius_(0.0),
  left_wheel_old_pos_(0.0),
  right_wheel_old_pos_(0.0),
  velocity_rolling_window_size_(velocity_rolling_window_size),
  linear_accumulator_(velocity_rolling_window_size),
  angular_accumulator_(velocity_rolling_window_size)
{
}

void Odometry::init(const rclcpp::Time & time)
{
  // Reset accumulators and timestamp:
  resetAccumulators();
  timestamp_ = time;
  linear_ = 0.0;
  angular_ = 0.0;
}

bool Odometry::update(double left_pos, double right_pos, const rclcpp::Time & time)
{
  // We cannot estimate the speed with very small time intervals:
  const double dt = time.seconds() - timestamp_.seconds();
  if (dt < 0.0001)
  {
    return false;  // Interval too small to integrate with
  }

  // Get current wheel joint positions:
  const double left_wheel_cur_pos = left_pos * left_wheel_radius_;
  const double right_wheel_cur_pos = right_pos * right_wheel_radius_;

  // Estimate velocity of wheels using old and current position:
  const double left_wheel_est_vel = left_wheel_cur_pos - left_wheel_old_pos_;
  const double right_wheel_est_vel = right_wheel_cur_pos - right_wheel_old_pos_;

  // Update old position with current:
  left_wheel_old_pos_ = left_wheel_cur_pos;
  right_wheel_old_pos_ = right_wheel_cur_pos;

  updateFromVelocity(left_wheel_est_vel, right_wheel_est_vel, time);

  return true;
}

bool Odometry::updateFromVelocity(double left_vel, double right_vel, const rclcpp::Time & time)
{
  const double dt = time.seconds() - timestamp_.seconds();
  if (dt < 0.0001)
  {
    return false;
  }

  // Wheel displacement increments, already converted to metres by update().
  // Keep the original exact pose integration in BOTH estimator modes.
  const double linear = (left_vel + right_vel) * 0.5;
  const double angular = (right_vel - left_vel) / wheel_separation_;
  integrateExact(linear, angular);

  const double previous_time_s = timestamp_.seconds();
  timestamp_ = time;

  if (!use_time_window_)
  {
    // Stock ROS 2 Humble behavior, unchanged when rolling_mean is selected.
    linear_accumulator_.accumulate(linear / dt);
    angular_accumulator_.accumulate(angular / dt);
    linear_ = linear_accumulator_.getRollingMean();
    angular_ = angular_accumulator_.getRollingMean();
    return true;
  }

  // Maintain cumulative *body-frame wheel travel*, not world-frame odom X.
  cumulative_travel_m_ += linear;
  cumulative_wheel_yaw_rad_ += angular;

  // Do not turn a large control-time discontinuity into a velocity pulse.
  // The pose integration above is intentionally left unchanged.
  if (dt > 0.5)
  {
    clearVelocityHistory();
    appendVelocitySample(time.seconds());
    linear_ = 0.0;
    angular_ = 0.0;
    return true;
  }

  if (velocity_history_count_ == 0)
  {
    // Baseline at the beginning of the first normal interval.
    const double current_travel = cumulative_travel_m_;
    const double current_yaw = cumulative_wheel_yaw_rad_;
    cumulative_travel_m_ -= linear;
    cumulative_wheel_yaw_rad_ -= angular;
    appendVelocitySample(previous_time_s);
    cumulative_travel_m_ = current_travel;
    cumulative_wheel_yaw_rad_ = current_yaw;
  }

  appendVelocitySample(time.seconds());
  computeTimeWindowVelocity(time.seconds());
  return true;
}

void Odometry::setVelocityEstimation(bool use_time_window, double time_window_s)
{
  use_time_window_ = use_time_window;
  time_window_s_ = time_window_s;
  resetAccumulators();
  linear_ = 0.0;
  angular_ = 0.0;
}

void Odometry::clearVelocityHistory()
{
  velocity_history_start_ = 0;
  velocity_history_count_ = 0;
  cumulative_travel_m_ = 0.0;
  cumulative_wheel_yaw_rad_ = 0.0;
}

void Odometry::appendVelocitySample(double time_s)
{
  size_t index = (velocity_history_start_ + velocity_history_count_) % VELOCITY_HISTORY_CAPACITY;
  if (velocity_history_count_ == VELOCITY_HISTORY_CAPACITY)
  {
    // Fixed-capacity ring buffer: no allocations in the real-time update loop.
    index = velocity_history_start_;
    velocity_history_start_ = (velocity_history_start_ + 1) % VELOCITY_HISTORY_CAPACITY;
  }
  else
  {
    ++velocity_history_count_;
  }
  velocity_history_[index] = {time_s, cumulative_travel_m_, cumulative_wheel_yaw_rad_};
}

void Odometry::computeTimeWindowVelocity(double current_time_s)
{
  if (velocity_history_count_ < 2)
  {
    linear_ = 0.0;
    angular_ = 0.0;
    return;
  }

  const auto sample = [this](size_t offset) -> const VelocitySample &
  {
    return velocity_history_[
      (velocity_history_start_ + offset) % VELOCITY_HISTORY_CAPACITY];
  };

  const auto & first = sample(0);
  const auto & last = sample(velocity_history_count_ - 1);
  const double target_time_s = current_time_s - time_window_s_;

  // During startup use the available shorter interval. Once a full window
  // exists, interpolate cumulative travel at the exact time (now - T).
  double past_time_s = first.time_s;
  double past_travel = first.travel_m;
  double past_yaw = first.yaw_rad;

  if (target_time_s > first.time_s)
  {
    // Search backward: normally only about T * controller_rate samples.
    for (size_t i = velocity_history_count_ - 1; i > 0; --i)
    {
      const auto & older = sample(i - 1);
      const auto & newer = sample(i);
      if (older.time_s <= target_time_s)
      {
        const double span_s = newer.time_s - older.time_s;
        if (span_s <= 0.0)
        {
          break;
        }
        const double fraction = (target_time_s - older.time_s) / span_s;
        past_time_s = target_time_s;
        past_travel = older.travel_m + fraction * (newer.travel_m - older.travel_m);
        past_yaw = older.yaw_rad + fraction * (newer.yaw_rad - older.yaw_rad);
        break;
      }
    }
  }

  const double elapsed_s = last.time_s - past_time_s;
  if (elapsed_s < 0.0001)
  {
    linear_ = 0.0;
    angular_ = 0.0;
    return;
  }
  linear_ = (last.travel_m - past_travel) / elapsed_s;
  angular_ = (last.yaw_rad - past_yaw) / elapsed_s;
}

void Odometry::updateOpenLoop(double linear, double angular, const rclcpp::Time & time)
{
  /// Save last linear and angular velocity:
  linear_ = linear;
  angular_ = angular;

  /// Integrate odometry:
  const double dt = time.seconds() - timestamp_.seconds();
  timestamp_ = time;
  integrateExact(linear * dt, angular * dt);
}

void Odometry::resetOdometry()
{
  clearVelocityHistory();
  linear_ = 0.0;
  angular_ = 0.0;
  x_ = 0.0;
  y_ = 0.0;
  heading_ = 0.0;
}

void Odometry::setWheelParams(
  double wheel_separation, double left_wheel_radius, double right_wheel_radius)
{
  wheel_separation_ = wheel_separation;
  left_wheel_radius_ = left_wheel_radius;
  right_wheel_radius_ = right_wheel_radius;
}

void Odometry::setVelocityRollingWindowSize(size_t velocity_rolling_window_size)
{
  velocity_rolling_window_size_ = velocity_rolling_window_size;

  resetAccumulators();
}

void Odometry::integrateRungeKutta2(double linear, double angular)
{
  const double direction = heading_ + angular * 0.5;

  /// Runge-Kutta 2nd order integration:
  x_ += linear * cos(direction);
  y_ += linear * sin(direction);
  heading_ += angular;
}

void Odometry::integrateExact(double linear, double angular)
{
  if (fabs(angular) < 1e-6)
  {
    integrateRungeKutta2(linear, angular);
  }
  else
  {
    /// Exact integration (should solve problems when angular is zero):
    const double heading_old = heading_;
    const double r = linear / angular;
    heading_ += angular;
    x_ += r * (sin(heading_) - sin(heading_old));
    y_ += -r * (cos(heading_) - cos(heading_old));
  }
}

void Odometry::resetAccumulators()
{
  linear_accumulator_ = RollingMeanAccumulator(velocity_rolling_window_size_);
  angular_accumulator_ = RollingMeanAccumulator(velocity_rolling_window_size_);
  clearVelocityHistory();
}

}  // namespace diff_drive_controller
