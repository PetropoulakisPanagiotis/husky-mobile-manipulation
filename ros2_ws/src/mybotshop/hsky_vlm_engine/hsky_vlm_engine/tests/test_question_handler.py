"""Offline contract tests for ROS-topic-question-to-DescribeImage adapter."""
from __future__ import annotations

import importlib
import sys
import types
import unittest
from types import SimpleNamespace
from unittest.mock import patch


class FakeLogger:
    def __init__(self):
        self.info_messages = []
        self.warnings = []
        self.errors = []

    def info(self, message):
        self.info_messages.append(message)

    def warning(self, message):
        self.warnings.append(message)

    def error(self, message):
        self.errors.append(message)


class FakeFuture:
    def __init__(self):
        self.callback = None
        self.response = None
        self.exception = None

    def add_done_callback(self, callback):
        self.callback = callback

    def finish(self, *, success=True, answer="A box.", message="OK"):
        self.response = SimpleNamespace(success=success, answer=answer, message=message)
        self.callback(self)

    def fail(self, exception):
        self.exception = exception
        self.callback(self)

    def result(self):
        if self.exception is not None:
            raise self.exception
        return self.response


class FakeClient:
    def __init__(self):
        self.ready = True
        self.prompts = []
        self.futures = []
        self.fail_request = False

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        if self.fail_request:
            raise RuntimeError("no service")
        self.prompts.append(request.prompt)
        future = FakeFuture()
        self.futures.append(future)
        return future


class FakeNode:
    def __init__(self, name):
        self.name = name
        self.params = {}
        self.logger = FakeLogger()
        self.client = FakeClient()
        self.sub_callback = None
        self.topic = None
        self.service = None
        self.timer_callback = None

    def declare_parameter(self, key, value):
        self.params[key] = value

    def get_parameter(self, key):
        return SimpleNamespace(value=self.params[key])

    def get_logger(self):
        return self.logger

    def create_client(self, msg_type, service_name):
        self.service = service_name
        return self.client

    def create_subscription(self, msg_type, topic_name, callback, qos):
        self.sub_callback = callback
        self.topic = topic_name
        return object()

    def create_timer(self, interval, callback):
        self.timer_callback = callback
        return object()


class TestQuestionHandler(unittest.TestCase):
    def setUp(self):
        fake_rclpy = types.ModuleType("rclpy")
        fake_rclpy.init = lambda **kwargs: None
        fake_rclpy.shutdown = lambda: None
        fake_rclpy.ok = lambda: True
        fake_rclpy.spin = lambda node: None
        fake_ros_node = types.ModuleType("rclpy.node")
        fake_ros_node.Node = FakeNode
        fake_executors = types.ModuleType("rclpy.executors")
        fake_executors.ExternalShutdownException = RuntimeError
        fake_std_msgs = types.ModuleType("std_msgs")
        fake_std_msgs_msg = types.ModuleType("std_msgs.msg")
        fake_std_msgs_msg.String = lambda data="": SimpleNamespace(data=data)
        fake_interfaces = types.ModuleType("hsky_vlm_interfaces")
        fake_srv = types.ModuleType("hsky_vlm_interfaces.srv")
        class Request:
            def __init__(self):
                self.prompt = ""
        fake_srv.DescribeImage = type("DescribeImage", (), {"Request": Request})
        self.patcher = patch.dict(sys.modules, {
            "rclpy": fake_rclpy,
            "rclpy.node": fake_ros_node,
            "rclpy.executors": fake_executors,
            "std_msgs": fake_std_msgs,
            "std_msgs.msg": fake_std_msgs_msg,
            "hsky_vlm_interfaces": fake_interfaces,
            "hsky_vlm_interfaces.srv": fake_srv,
        })
        self.patcher.start()
        sys.modules.pop("hsky_vlm_engine.question_handler", None)
        self.mod = importlib.import_module("hsky_vlm_engine.question_handler")
        self.node = self.mod.VLMQuestionHandler()

    def tearDown(self):
        sys.modules.pop("hsky_vlm_engine.question_handler", None)
        self.patcher.stop()

    def send(self, text):
        self.node.sub_callback(SimpleNamespace(data=text))

    def test_subscribes_to_question_and_targets_custom_service(self):
        self.assertEqual(self.node.topic, "/husky/vlm_question")
        self.assertEqual(self.node.service, "/hsky_vlm_camera/describe_image")

    def test_forwards_question_verbatim_async_no_extra_publication(self):
        self.send("What is inside the basket?")
        self.assertEqual(self.node.client.prompts, ["What is inside the basket?"])
        self.assertEqual(self.node._active.prompt, "What is inside the basket?")
        self.node.client.futures[0].finish()
        self.assertIsNone(self.node._active)
        self.assertIn("[ANSWER]", " ".join(self.node.logger.info_messages))

    def test_fifo_queues_while_waiting_for_first_answer(self):
        self.send("One")
        self.send("Two")
        self.assertEqual(self.node.client.prompts, ["One"])
        self.node.client.futures[0].finish()
        self.node.timer_callback()
        self.assertEqual(self.node.client.prompts, ["One", "Two"])

    def test_service_missing_requeues_until_ready(self):
        self.node.client.ready = False
        self.send("Wait for service")
        self.assertEqual(len(self.node._pending), 1)
        self.assertEqual(self.node.client.prompts, [])
        self.node.client.ready = True
        self.node.timer_callback()
        self.assertEqual(self.node.client.prompts, ["Wait for service"])

    def test_busy_reply_is_retried_without_duplicate_active_requests(self):
        self.send("Busy question")
        self.node.client.futures[0].finish(success=False, message="BUSY: another request")
        self.assertEqual(len(self.node._pending), 1)
        self.node.timer_callback()
        self.assertEqual(self.node.client.prompts, ["Busy question"])
        self.node._retry_after = 0
        self.node.timer_callback()
        self.assertEqual(self.node.client.prompts, ["Busy question", "Busy question"])
        self.node.client.futures[1].finish()
        self.assertEqual(len(self.node._pending), 0)

    def test_invalid_question_ignored(self):
        self.send("")
        self.send("   ")
        self.send("x" * 4097)
        self.assertEqual(self.node.client.prompts, [])
        self.assertEqual(len(self.node._pending), 0)

    def test_application_error_is_logged_without_retry(self):
        self.send("No camera available")
        self.node.client.futures[0].finish(success=False, message="CAPTURE_TIMEOUT")
        self.node.timer_callback()
        self.assertEqual(self.node.client.prompts, ["No camera available"])
        self.assertTrue(self.node.logger.errors)

    def test_ros_service_errors_retried_bounded(self):
        self.send("Transient")
        for i in range(3):
            self.node.client.futures[i].fail(RuntimeError("connection lost"))
            self.node._retry_after = 0
            self.node.timer_callback()
        self.assertEqual(len(self.node.client.prompts), 3)
        self.assertEqual(len(self.node._pending), 0)
        self.assertIsNone(self.node._active)

    def test_queue_is_bounded_when_server_is_offline(self):
        self.node.client.ready = False
        for i in range(24):
            self.send(f"question {i}")
        self.assertEqual(len(self.node._pending), 20)
        self.assertEqual(self.node._pending[0].prompt, "question 0")
        self.assertEqual(self.node._pending[-1].prompt, "question 19")

    def test_busy_retry_keeps_queue_bounded(self):
        self.send("processing")
        self.node.client.ready = False
        for i in range(20):
            self.send(f"queued {i}")
        self.assertEqual(len(self.node._pending), 20)
        self.node.client.futures[0].finish(success=False, message="BUSY: VLM")
        self.assertEqual(len(self.node._pending), 20)
        self.assertEqual(self.node._pending[0].prompt, "processing")
        self.assertEqual(self.node._pending[-1].prompt, "queued 18")


if __name__ == "__main__":
    unittest.main()
