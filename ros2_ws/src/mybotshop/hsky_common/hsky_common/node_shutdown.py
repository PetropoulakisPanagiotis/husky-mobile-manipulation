"""Run a ROS node and finish its stop actions before closing the ROS context."""

from contextlib import ExitStack
import signal

import rclpy
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions


def run_ros_node(create_node, args=None, *, before_shutdown=None):
    stop_requested = False

    def request_stop(_signal, _frame):
        nonlocal stop_requested
        stop_requested = True

    with ExitStack() as cleanup:
        for sig in (signal.SIGINT, signal.SIGTERM):
            previous = signal.signal(sig, request_stop)
            cleanup.callback(signal.signal, sig, previous)
        rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
        cleanup.callback(rclpy.try_shutdown)
        node = create_node()
        cleanup.callback(node.destroy_node)
        executor = SingleThreadedExecutor()
        try:
            executor.add_node(node)
            while rclpy.ok() and not stop_requested:
                executor.spin_once(timeout_sec=0.1)
        finally:
            executor.shutdown()
            if before_shutdown is not None and rclpy.ok():
                before_shutdown(node)


def wait_for_final_twist(node, publisher):
    if not publisher.wait_for_all_acked(Duration(seconds=0.25)):
        node.get_logger().warning("Timed out waiting for final zero Twist acknowledgement")
