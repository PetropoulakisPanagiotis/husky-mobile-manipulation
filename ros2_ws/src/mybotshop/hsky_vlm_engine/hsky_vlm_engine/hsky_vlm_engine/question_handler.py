"""Forward ROS String VLM questions to the existing DescribeImage service.

A ROS publisher may send a question to /husky/vlm_question as
std_msgs/String. This node subscribes to that topic and calls the unchanged
/hsky_vlm_camera/describe_image service asynchronously.

The camera service owns inference and publishes /hsky_vlm_camera/result.
"""

from __future__ import annotations

import time
from collections import deque
from dataclasses import dataclass

import rclpy
from hsky_vlm_interfaces.srv import DescribeImage
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import String


@dataclass
class _Question:
    prompt: str
    attempts: int = 0


class VLMQuestionHandler(Node):
    """FIFO asynchronous service adapter; never blocks the ROS executor."""

    def __init__(self) -> None:
        super().__init__("hsky_vlm_question_handler")
        self.declare_parameter("question_topic", "/husky/vlm_question")
        self.declare_parameter("service_name", "/hsky_vlm_camera/describe_image")
        self.declare_parameter("max_pending_questions", 20)
        self.declare_parameter("max_prompt_chars", 4096)
        self.declare_parameter("retry_busy_seconds", 2.0)
        self.declare_parameter("max_service_error_retries", 2)

        self._question_topic = str(self.get_parameter("question_topic").value).strip()
        self._service_name = str(self.get_parameter("service_name").value).strip()
        self._capacity = int(self.get_parameter("max_pending_questions").value)
        self._max_prompt_chars = int(self.get_parameter("max_prompt_chars").value)
        self._retry_busy_seconds = float(self.get_parameter("retry_busy_seconds").value)
        self._max_service_error_retries = int(
            self.get_parameter("max_service_error_retries").value
        )
        if not self._question_topic or not self._service_name:
            raise ValueError("question_topic and service_name must not be empty")
        if self._capacity < 1 or self._max_prompt_chars < 1:
            raise ValueError("max_pending_questions and max_prompt_chars must be positive")
        if not (0.1 <= self._retry_busy_seconds <= 3600):
            raise ValueError("retry_busy_seconds must be between 0.1 and 3600")
        if self._max_service_error_retries < 0:
            raise ValueError("max_service_error_retries cannot be negative")

        self._pending: deque[_Question] = deque()
        self._active: _Question | None = None
        self._retry_after = 0.0
        self._last_unavailable_log = 0.0

        self._client = self.create_client(DescribeImage, self._service_name)
        self._subscription = self.create_subscription(
            String, self._question_topic, self._on_question, 10
        )
        # Poll only availability; never wait_for_service or spin in callbacks.
        self._timer = self.create_timer(0.5, self._dispatch)
        self.get_logger().info(
            f"Question handler ready: {self._question_topic} (std_msgs/String) "
            f"-> {self._service_name} (DescribeImage); "
            f"queue capacity {self._capacity}"
        )

    def _on_question(self, msg: String) -> None:
        prompt = msg.data
        if not isinstance(prompt, str) or not prompt.strip():
            self.get_logger().warning("Ignoring empty VLM question")
            return
        if len(prompt) > self._max_prompt_chars:
            self.get_logger().warning(
                f"Ignoring VLM question longer than {self._max_prompt_chars} chars"
            )
            return
        if len(self._pending) >= self._capacity:
            self.get_logger().error(
                "Question handler queue full; ignoring newest question"
            )
            return
        self._pending.append(_Question(prompt=prompt))
        self.get_logger().info(
            f"[QUESTION] queued question ({len(self._pending)} pending): {prompt[:180]}"
        )
        self._dispatch()  # Promptly send if the service is already ready.

    def _dispatch(self) -> None:
        if self._active is not None or not self._pending:
            return
        now = time.monotonic()
        if now < self._retry_after:
            return
        if not self._client.service_is_ready():
            if now - self._last_unavailable_log >= 10.0:
                self._last_unavailable_log = now
                self.get_logger().warning(
                    f"VLM service {self._service_name} not available; "
                    "question retained in queue"
                )
            return

        question = self._pending[0]
        req = DescribeImage.Request()
        req.prompt = question.prompt
        try:
            future = self._client.call_async(req)
        except Exception as exc:
            self.get_logger().error(f"Could not send VLM service request: {exc}")
            self._retry_after = now + self._retry_busy_seconds
            return

        self._pending.popleft()
        self._active = question
        future.add_done_callback(self._on_result)
        self.get_logger().info(f"[QUESTION] service request sent: {question.prompt[:180]}")

    def _on_result(self, future) -> None:
        question = self._active
        self._active = None
        if question is None:
            self.get_logger().error("Unexpected VLM service reply without an active question")
            return
        try:
            response = future.result()
        except Exception as exc:
            self._retry_service_error(question, f"service call failed: {exc}")
            return
        if response is None:
            self._retry_service_error(question, "service returned no response")
            return
        if response.success:
            # The camera node publishes VlmResult separately. Do not re-publish
            # it here, which would duplicate the result stream.
            self.get_logger().info(
                f"[ANSWER] {question.prompt[:120]} -> {response.answer[:350]} "
                "(camera node publishes VlmResult separately)"
            )
        elif str(response.message).startswith("BUSY:"):
            # A manual/rqt service request might currently be using the VLM.
            # Requeue instead of losing the pending question.
            if len(self._pending) >= self._capacity:
                self._pending.pop()  # Prefer retrying the older in-flight request.
                self.get_logger().warning(
                    "Question queue full while VLM was busy; dropped newest pending question"
                )
            self._pending.appendleft(question)
            self._retry_after = time.monotonic() + self._retry_busy_seconds
            self.get_logger().warning(
                f"VLM is busy; retrying queued question after "
                f"{self._retry_busy_seconds:g}s"
            )
        else:
            self.get_logger().error(
                f"[QUESTION FAILED] {question.prompt[:120]}: {response.message}"
            )
        # Let the timer dispatch the next question on its next tick.

    def _retry_service_error(self, question: _Question, message: str) -> None:
        question.attempts += 1
        if question.attempts <= self._max_service_error_retries:
            if len(self._pending) >= self._capacity:
                self._pending.pop()
                self.get_logger().warning(
                    "Question queue full during service retry; dropped newest pending question"
                )
            self._pending.appendleft(question)
            self._retry_after = time.monotonic() + self._retry_busy_seconds
            self.get_logger().warning(
                f"{message}; retry {question.attempts}/{self._max_service_error_retries}"
            )
        else:
            self.get_logger().error(
                f"[QUESTION FAILED] {question.prompt[:120]}: {message}; retries exhausted"
            )


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = VLMQuestionHandler()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
