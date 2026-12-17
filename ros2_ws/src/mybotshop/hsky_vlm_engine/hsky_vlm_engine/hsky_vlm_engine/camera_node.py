"""ROS 2 on-demand image + prompt -> VLM answer + captured ROS image.

One service request subscribes to the camera, captures one post-request frame,
unsubscribes, runs CPU inference, and returns the result directly. The service
callback runs on a MultiThreadedExecutor, leaving threads free for image callbacks.
The model never controls actuators or asserts successful payload verification.
"""

from __future__ import annotations

import threading
import uuid
from dataclasses import dataclass, field

import rclpy
from cv_bridge import CvBridge
from PIL import Image
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image as ROSImage

from hsky_vlm_interfaces.srv import DescribeImage
from hsky_vlm_interfaces.msg import VlmResult

from .capture_policy import CaptureLimits, validate_image_stamp
from .engine import HskyVLMConfig, HskyVLMEngine


@dataclass
class _Capture:
    """State owned by one service request, synchronized across executor threads."""

    trigger_ros_seconds: float
    event: threading.Event = field(default_factory=threading.Event)
    lock: threading.Lock = field(default_factory=threading.Lock)
    image: ROSImage | None = None
    last_rejection: str | None = None


class HskyVLMImageNode(Node):
    """On-demand visual inspection service, with only one request in flight."""

    def __init__(self) -> None:
        super().__init__("hsky_vlm_camera")
        self.declare_parameter("image_topic", "/husky/basket_camera/color/image")
        self.declare_parameter("result_topic", "/hsky_vlm_camera/result")
        self.declare_parameter("capture_timeout_seconds", 5.0)
        self.declare_parameter("max_image_age_seconds", 2.0)
        self.declare_parameter("max_future_skew_seconds", 0.2)
        self.declare_parameter("cpu_threads", 4)
        self.declare_parameter("max_new_tokens", 128)
        self.declare_parameter("max_prompt_chars", 4096)

        self._image_topic = str(self.get_parameter("image_topic").value).strip()
        if not self._image_topic:
            raise ValueError("image_topic must not be empty")

        self._limits = CaptureLimits(
            capture_timeout_seconds=float(
                self.get_parameter("capture_timeout_seconds").value
            ),
            max_image_age_seconds=float(
                self.get_parameter("max_image_age_seconds").value
            ),
            max_future_skew_seconds=float(
                self.get_parameter("max_future_skew_seconds").value
            ),
        )
        self._config = HskyVLMConfig(
            cpu_threads=int(self.get_parameter("cpu_threads").value),
            max_new_tokens=int(self.get_parameter("max_new_tokens").value),
        )
        self._max_prompt_chars = int(self.get_parameter("max_prompt_chars").value)
        if self._max_prompt_chars <= 0:
            raise ValueError("max_prompt_chars must be positive")

        self._bridge = CvBridge()
        self._model: HskyVLMEngine | None = None  # Lazy-load once; reuse after success.
        self._state_lock = threading.Lock()
        self._busy = False
        self._closing = False
        self._capture: _Capture | None = None
        self._image_sub = None  # Remains None between service requests.

        # Reentrant callbacks + MultiThreadedExecutor allow the camera callback to
        # execute while the service callback waits for the image or CPU inference.
        self._callback_group = ReentrantCallbackGroup()
        # An absolute, documented service name for clients and the rqt panel.
        # The old ~/describe_image was equivalent for the default node name,
        # but showing the resolved name makes ROS discovery easier to debug.
        self._result_topic = str(self.get_parameter("result_topic").value).strip()
        if not self._result_topic:
            raise ValueError("result_topic must not be empty")
        self._result_pub = self.create_publisher(
            VlmResult, self._result_topic, 10,
        )
        self._service_name = "/hsky_vlm_camera/describe_image"
        self._service = self.create_service(
            DescribeImage,
            self._service_name,
            self._on_describe,
            callback_group=self._callback_group,
        )
        self.get_logger().info(
            "SERVICE READY: %s [hsky_vlm_interfaces/srv/DescribeImage]; "
            "camera %s (subscribed only on request)"
            % (self._service_name, self._image_topic)
        )

    def _ros_seconds(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_describe(
        self, request: DescribeImage.Request, response: DescribeImage.Response
    ) -> DescribeImage.Response:
        """Returns only after capture and inference, or with an explicit failure."""
        response.prompt = request.prompt  # Echo even for rejected requests.
        response.success = False
        response.answer = ""
        # `response.image` defaults to an empty sensor_msgs/Image on failure.
        prompt = request.prompt.strip()
        if not prompt:
            response.message = "INVALID_PROMPT: prompt must not be empty"
            return response
        if len(prompt) > self._max_prompt_chars:
            response.message = "INVALID_PROMPT: prompt exceeds max_prompt_chars"
            return response

        with self._state_lock:
            if self._closing:
                response.message = "SHUTTING_DOWN: node is stopping"
                return response
            if self._busy or self._image_sub is not None:
                response.message = "BUSY: another inspection is in progress"
                return response
            self._busy = True

        try:
            captured, capture_error = self._capture_one_frame()
            if captured is None:
                response.message = capture_error
                self.get_logger().warning(capture_error)
                return response

            # Preserve the ORIGINAL ROS image message and its header/encoding/data,
            # rather than returning a regenerated image that may lose information.
            response.image = captured
            rgb = self._bridge.imgmsg_to_cv2(captured, desired_encoding="rgb8")
            pil_image = Image.fromarray(rgb)
            if self._model is None:
                self.get_logger().info("Loading SmolVLM on %s" % self._config.device)
                self._model = HskyVLMEngine(self._config)

            answer = self._model.generate(pil_image, prompt)
            if not answer.strip():
                response.message = "INFERENCE_FAILED: model returned an empty answer"
                return response

            response.answer = answer
            response.success = True  # Generation succeeded; NOT task verification.
            response.message = "OK: VLM description generated (not safety verified)"
            # Service responses are point-to-point. This separate ROS topic lets
            # ROS subscribers observe results from any client, including rqt.
            result = VlmResult()
            result.header = captured.header
            result.result_id = str(uuid.uuid4())
            result.prompt = request.prompt
            result.answer = answer
            result.image = captured
            try:
                self._result_pub.publish(result)
                self.get_logger().info(
                    f"VLM result published: {result.result_id} -> {self._result_topic}"
                )
            except Exception as publish_exc:
                # Preserve the successful service reply if result publication
                # fails; the user should still receive the model answer.
                self.get_logger().error(f"VLM result topic publish failed: {publish_exc}")
            return response
        except Exception as exc:
            response.message = f"INFERENCE_FAILED: {type(exc).__name__}: {exc}"
            self.get_logger().error(response.message)
            return response
        finally:
            with self._state_lock:
                self._busy = False

    def _capture_one_frame(self) -> tuple[ROSImage | None, str]:
        """Create a temporary subscriber, wait, and remove it before returning."""
        trigger_ros_seconds = self._ros_seconds()
        if trigger_ros_seconds <= 0:
            return None, "CLOCK_UNAVAILABLE: ROS clock is not initialized"

        capture = _Capture(trigger_ros_seconds=trigger_ros_seconds)
        self._capture = capture
        image: ROSImage | None = None
        error = ""
        try:
            # Volatile sensor-data QoS requests new frames, not historical samples.
            self._image_sub = self.create_subscription(
                ROSImage,
                self._image_topic,
                self._on_image,
                qos_profile_sensor_data,
                callback_group=self._callback_group,
            )
            self.get_logger().info("Camera subscribed for on-demand capture")
            # Uses wall time, so a frozen ROS simulation clock cannot hang capture.
            captured_in_time = capture.event.wait(self._limits.capture_timeout_seconds)
            with capture.lock:
                image = capture.image if captured_in_time else None
                reason = capture.last_rejection
            if image is None:
                error = "CAPTURE_TIMEOUT: no valid post-request image"
                if reason:
                    error += "; last rejection: " + reason
        except Exception as exc:
            error = f"CAPTURE_FAILED: {type(exc).__name__}: {exc}"
            image = None
        finally:
            sub = self._image_sub
            if sub is not None:
                try:
                    if self.destroy_subscription(sub):
                        self._image_sub = None
                        self.get_logger().info("Temporary camera subscription removed")
                    else:
                        error = "UNSUBSCRIBE_FAILED: restart node before retrying"
                        image = None
                        self.get_logger().error(error)
                except Exception as exc:
                    error = f"UNSUBSCRIBE_FAILED: {type(exc).__name__}: {exc}"
                    image = None
                    self.get_logger().error(error)
            self._capture = None
        return image, error

    def _on_image(self, msg: ROSImage) -> None:
        capture = self._capture
        if capture is None:
            return
        now = self._ros_seconds()
        reason = validate_image_stamp(
            stamp_sec=int(msg.header.stamp.sec),
            stamp_nanosec=int(msg.header.stamp.nanosec),
            trigger_ros_seconds=capture.trigger_ros_seconds,
            now_ros_seconds=now,
            limits=self._limits,
        )
        with capture.lock:
            if capture.event.is_set():
                return  # Only one accepted frame.
            if reason is not None:
                capture.last_rejection = reason
                return
            capture.image = msg
            capture.event.set()

    def close(self) -> None:
        """Wake a pending capture on shutdown; inference cannot be preempted."""
        with self._state_lock:
            self._closing = True
        if self._capture is not None:
            self._capture.event.set()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = None
    executor = MultiThreadedExecutor(num_threads=3)
    try:
        node = HskyVLMImageNode()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.close()
        stopped = executor.shutdown(timeout_sec=2.0)
        if not stopped and node is not None:
            node.get_logger().warning(
                "Inference still running; service callback cannot be preempted."
            )
        if node is not None and stopped:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
