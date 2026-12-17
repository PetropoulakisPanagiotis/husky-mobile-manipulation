#!/usr/bin/env python3
"""
Live MOLA-vs-ground-truth evaluator for a planar mobile robot.

Default inputs:
  Ground truth: /husky/localization/ground_truth
  MOLA:         /husky/mola/lidar_odometry/pose

Both inputs are nav_msgs/msg/Odometry.

The evaluator removes the initial pose/yaw of each trajectory independently.
That means it measures how well MOLA follows the ground-truth motion, without
penalizing a harmless initial map<->odom offset.

Reported metrics:
  - current planar position error [m]
  - current yaw error [deg]
  - position RMSE [m]
  - yaw RMSE [deg]
  - maximum observed errors
  - ground-truth distance traveled [m]
  - endpoint drift as % of traveled distance

No TF is required for this evaluator.
"""

import math
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from nav_msgs.msg import Odometry


def stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + 1e-9 * float(stamp.nanosec)


def yaw_from_quaternion(q) -> float:
    # Standard quaternion -> yaw extraction.
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def relative_xy(x, y, x0, y0, yaw0):
    """Express displacement from initial pose in the initial heading frame."""
    dx = x - x0
    dy = y - y0
    c = math.cos(yaw0)
    s = math.sin(yaw0)
    return (
        c * dx + s * dy,
        -s * dx + c * dy,
    )


class MolaGroundTruthEvaluator(Node):
    def __init__(self):
        super().__init__("mola_ground_truth_evaluator")

        self.declare_parameter(
            "ground_truth_topic",
            "/husky/localization/ground_truth",
        )
        self.declare_parameter(
            "mola_topic",
            "/husky/mola/lidar_odometry/pose",
        )
        self.declare_parameter("sync_slop_sec", 0.08)
        self.declare_parameter("report_every", 20)
        self.declare_parameter("buffer_size", 500)

        self.gt_topic = (
            self.get_parameter("ground_truth_topic").get_parameter_value().string_value
        )
        self.mola_topic = (
            self.get_parameter("mola_topic").get_parameter_value().string_value
        )
        self.sync_slop = (
            self.get_parameter("sync_slop_sec").get_parameter_value().double_value
        )
        self.report_every = max(
            1, self.get_parameter("report_every").get_parameter_value().integer_value
        )
        buffer_size = max(
            10, self.get_parameter("buffer_size").get_parameter_value().integer_value
        )

        # BEST_EFFORT subscriber is compatible with typical simulator/sensor
        # publishers and can also subscribe to RELIABLE publishers.
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.gt_buffer = deque(maxlen=buffer_size)
        self.mola_buffer = deque(maxlen=buffer_size)

        self.create_subscription(
            Odometry, self.gt_topic, self._gt_callback, qos
        )
        self.create_subscription(
            Odometry, self.mola_topic, self._mola_callback, qos
        )

        self.initialized = False

        self.gt_x0 = self.gt_y0 = self.gt_yaw0 = 0.0
        self.m_x0 = self.m_y0 = self.m_yaw0 = 0.0

        self.prev_gt_rel = None
        self.gt_distance = 0.0

        self.n = 0
        self.sum_pos_sq = 0.0
        self.sum_yaw_sq = 0.0
        self.max_pos_err = 0.0
        self.max_yaw_err = 0.0
        self.last_pos_err = 0.0
        self.last_yaw_err = 0.0
        self.last_dt = 0.0

        self.get_logger().info(
            "MOLA vs GT evaluator started\n"
            f"  GT:   {self.gt_topic}\n"
            f"  MOLA: {self.mola_topic}\n"
            f"  sync tolerance: {self.sync_slop:.3f} s"
        )

    def _gt_callback(self, msg: Odometry):
        self.gt_buffer.append(msg)
        self._try_match()

    def _mola_callback(self, msg: Odometry):
        self.mola_buffer.append(msg)
        self._try_match()

    def _try_match(self):
        while self.gt_buffer and self.mola_buffer:
            mola = self.mola_buffer[0]
            tm = stamp_to_sec(mola.header.stamp)

            # Find GT sample with minimum timestamp difference.
            best_i = None
            best_dt = float("inf")
            for i, gt in enumerate(self.gt_buffer):
                dt = abs(stamp_to_sec(gt.header.stamp) - tm)
                if dt < best_dt:
                    best_dt = dt
                    best_i = i

            if best_i is not None and best_dt <= self.sync_slop:
                gt = self.gt_buffer[best_i]

                # Consume this MOLA message and GT samples up through the match.
                self.mola_buffer.popleft()
                for _ in range(best_i + 1):
                    self.gt_buffer.popleft()

                self._process_pair(gt, mola, best_dt)
                continue

            gt_oldest_t = stamp_to_sec(self.gt_buffer[0].header.stamp)
            gt_newest_t = stamp_to_sec(self.gt_buffer[-1].header.stamp)

            # MOLA sample is already older than the entire GT matching window.
            if gt_oldest_t > tm + self.sync_slop:
                self.mola_buffer.popleft()
                continue

            # GT has advanced beyond this MOLA sample and still no match.
            if gt_newest_t > tm + self.sync_slop:
                self.mola_buffer.popleft()
                continue

            # Otherwise future GT data may still match this MOLA sample.
            break

    def _process_pair(self, gt: Odometry, mola: Odometry, dt: float):
        gp = gt.pose.pose.position
        gq = gt.pose.pose.orientation
        mp = mola.pose.pose.position
        mq = mola.pose.pose.orientation

        gyaw = yaw_from_quaternion(gq)
        myaw = yaw_from_quaternion(mq)

        if not self.initialized:
            self.gt_x0 = gp.x
            self.gt_y0 = gp.y
            self.gt_yaw0 = gyaw

            self.m_x0 = mp.x
            self.m_y0 = mp.y
            self.m_yaw0 = myaw

            self.initialized = True

            self.get_logger().info(
                "Initial alignment captured:\n"
                f"  GT frame='{gt.header.frame_id}', child='{gt.child_frame_id}'\n"
                f"  MOLA frame='{mola.header.frame_id}', child='{mola.child_frame_id}'\n"
                f"  |timestamp difference|={dt:.4f} s\n"
                "Errors from now on are relative to these initial poses."
            )
            return

        gx, gy = relative_xy(
            gp.x, gp.y, self.gt_x0, self.gt_y0, self.gt_yaw0
        )
        mx, my = relative_xy(
            mp.x, mp.y, self.m_x0, self.m_y0, self.m_yaw0
        )

        gyaw_rel = wrap_angle(gyaw - self.gt_yaw0)
        myaw_rel = wrap_angle(myaw - self.m_yaw0)

        ex = mx - gx
        ey = my - gy
        pos_err = math.hypot(ex, ey)
        yaw_err = wrap_angle(myaw_rel - gyaw_rel)

        if self.prev_gt_rel is not None:
            self.gt_distance += math.hypot(
                gx - self.prev_gt_rel[0],
                gy - self.prev_gt_rel[1],
            )
        self.prev_gt_rel = (gx, gy)

        self.n += 1
        self.sum_pos_sq += pos_err * pos_err
        self.sum_yaw_sq += yaw_err * yaw_err
        self.max_pos_err = max(self.max_pos_err, pos_err)
        self.max_yaw_err = max(self.max_yaw_err, abs(yaw_err))
        self.last_pos_err = pos_err
        self.last_yaw_err = yaw_err
        self.last_dt = dt

        if self.n % self.report_every == 0:
            self._report()

    def _report(self):
        if self.n == 0:
            return

        pos_rmse = math.sqrt(self.sum_pos_sq / self.n)
        yaw_rmse = math.sqrt(self.sum_yaw_sq / self.n)
        yaw_err_deg = math.degrees(self.last_yaw_err)
        yaw_rmse_deg = math.degrees(yaw_rmse)
        max_yaw_deg = math.degrees(self.max_yaw_err)

        drift_pct = (
            100.0 * self.last_pos_err / self.gt_distance
            if self.gt_distance > 0.10
            else float("nan")
        )
        drift_text = (
            f"{drift_pct:.2f}%"
            if math.isfinite(drift_pct)
            else "n/a (robot has barely moved)"
        )

        self.get_logger().info(
            "\n"
            "========== MOLA vs Ground Truth ==========\n"
            f"synchronized samples : {self.n}\n"
            f"time mismatch         : {self.last_dt * 1000.0:.1f} ms\n"
            f"GT distance traveled  : {self.gt_distance:.3f} m\n"
            f"current XY error      : {self.last_pos_err:.4f} m\n"
            f"current yaw error     : {yaw_err_deg:+.3f} deg\n"
            f"XY RMSE               : {pos_rmse:.4f} m\n"
            f"yaw RMSE              : {yaw_rmse_deg:.3f} deg\n"
            f"max XY error          : {self.max_pos_err:.4f} m\n"
            f"max yaw error         : {max_yaw_deg:.3f} deg\n"
            f"endpoint drift        : {drift_text}\n"
            "=========================================="
        )

    def print_final_summary(self):
        if not self.initialized:
            self.get_logger().info("No synchronized GT/MOLA pair was received.")
            return

        if self.n == 0:
            self.get_logger().info(
                "Initial alignment was received, but no subsequent samples "
                "were available for error statistics."
            )
            return

        self.get_logger().info("Final statistics:")
        self._report()


def main(args=None):
    rclpy.init(args=args)
    node = MolaGroundTruthEvaluator()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.print_final_summary()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
