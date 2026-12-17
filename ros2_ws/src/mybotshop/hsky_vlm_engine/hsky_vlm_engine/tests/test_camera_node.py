"""ROS API simulation: concurrent service waits while image callback captures."""

import importlib
import sys
import threading
import time
import types
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from hsky_vlm_engine.capture_policy import CaptureLimits


class FakeLogger:
    def info(self, message):
        pass

    def warning(self, message):
        pass

    def error(self, message):
        pass


class FakeNode:
    def __init__(self, name):
        self.name = name
        self.now = 100.0
        self.params = {}
        self.sub = None
        self.sub_creations = 0
        self.sub_destructions = 0
        self.published = []
        self.pub_topic = None

    def declare_parameter(self, key, value):
        self.params[key] = value

    def get_parameter(self, key):
        return SimpleNamespace(value=self.params[key])

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(
            nanoseconds=round(self.now * 1e9)))

    def get_logger(self):
        return FakeLogger()

    def create_subscription(self, msg_type, topic, callback, qos, **kwargs):
        assert self.sub is None
        self.sub_creations += 1
        self.sub = SimpleNamespace(callback=callback, topic=topic)
        return self.sub

    def destroy_subscription(self, sub):
        assert self.sub is sub
        self.sub_destructions += 1
        self.sub = None
        return True

    def create_publisher(self, msg_type, topic, qos):
        self.pub_topic = topic
        return SimpleNamespace(publish=self.published.append)

    def create_service(self, *args, **kwargs):
        return SimpleNamespace(args=args)


class FakeBridge:
    def imgmsg_to_cv2(self, msg, desired_encoding):
        assert desired_encoding == "rgb8"
        return np.zeros((10, 10, 3), dtype="uint8")


class FakeEngine:
    init_count = 0
    seen_prompts = []
    wait_on_generation = None

    def __init__(self, config):
        self.__class__.init_count += 1

    def generate(self, image, prompt):
        self.__class__.seen_prompts.append(prompt)
        if self.wait_on_generation:
            self.wait_on_generation.wait(2)
        return "A basket containing visible metal items."


class TestCameraNode(unittest.TestCase):
    def setUp(self):
        fake_rclpy = types.ModuleType("rclpy")
        fake_rclpy.init = lambda **kwargs: None
        fake_rclpy.shutdown = lambda: None
        fake_rclpy.ok = lambda: True
        fake_node = types.ModuleType("rclpy.node")
        fake_node.Node = FakeNode
        fake_qos = types.ModuleType("rclpy.qos")
        fake_qos.qos_profile_sensor_data = object()
        fake_cb = types.ModuleType("rclpy.callback_groups")
        fake_cb.ReentrantCallbackGroup = lambda: object()
        fake_executors = types.ModuleType("rclpy.executors")
        fake_executors.MultiThreadedExecutor = object
        fake_executors.ExternalShutdownException = RuntimeError
        fake_cv = types.ModuleType("cv_bridge")
        fake_cv.CvBridge = FakeBridge
        fake_sensor = types.ModuleType("sensor_msgs")
        fake_sensor_msgs = types.ModuleType("sensor_msgs.msg")
        fake_sensor_msgs.Image = type("Image", (), {})
        fake_hsky_interfaces = types.ModuleType("hsky_vlm_interfaces")
        fake_hsky_srv = types.ModuleType("hsky_vlm_interfaces.srv")
        fake_hsky_msg = types.ModuleType("hsky_vlm_interfaces.msg")
        class VlmResult:
            def __init__(self):
                self.header = None
                self.result_id = ""
                self.prompt = ""
                self.answer = ""
                self.image = None
        fake_hsky_msg.VlmResult = VlmResult

        class Request:
            def __init__(self, prompt=""):
                self.prompt = prompt

        class Response:
            def __init__(self):
                self.success = False
                self.message = ""
                self.prompt = ""
                self.answer = ""
                self.image = SimpleNamespace(data=b"")

        fake_hsky_srv.DescribeImage = type("DescribeImage", (), {
            "Request": Request, "Response": Response
        })
        self.interfaces = fake_hsky_srv.DescribeImage
        stubs = {
            "rclpy": fake_rclpy,
            "rclpy.node": fake_node,
            "rclpy.qos": fake_qos,
            "rclpy.callback_groups": fake_cb,
            "rclpy.executors": fake_executors,
            "cv_bridge": fake_cv,
            "sensor_msgs": fake_sensor,
            "sensor_msgs.msg": fake_sensor_msgs,
            "hsky_vlm_interfaces": fake_hsky_interfaces,
            "hsky_vlm_interfaces.srv": fake_hsky_srv,
            "hsky_vlm_interfaces.msg": fake_hsky_msg,
        }
        self.patch = patch.dict(sys.modules, stubs)
        self.patch.start()
        sys.modules.pop("hsky_vlm_engine.camera_node", None)
        self.mod = importlib.import_module("hsky_vlm_engine.camera_node")
        self.mod.HskyVLMEngine = FakeEngine
        FakeEngine.init_count = 0
        FakeEngine.seen_prompts = []
        FakeEngine.wait_on_generation = None
        self.node = self.mod.HskyVLMImageNode()
        self.thread = None

    def tearDown(self):
        FakeEngine.wait_on_generation = None
        self.node.close()
        if self.thread is not None:
            self.thread.join(timeout=3)
            self.assertFalse(self.thread.is_alive())
        sys.modules.pop("hsky_vlm_engine.camera_node", None)
        self.patch.stop()

    def msg(self, stamp):
        sec = int(stamp)
        return SimpleNamespace(
            header=SimpleNamespace(
                stamp=SimpleNamespace(sec=sec, nanosec=round((stamp - sec)*1e9)),
                frame_id="basket_camera_color_optical_frame"),
            width=10, height=10, encoding="rgb8", data=bytes(300)
        )

    def request(self, prompt="Describe the contents"):
        return self.node._on_describe(
            self.interfaces.Request(prompt), self.interfaces.Response()
        )

    def start_request(self, prompt="Describe the contents"):
        result = {}
        self.thread = threading.Thread(
            target=lambda: result.setdefault("response", self.request(prompt))
        )
        self.thread.start()
        for _ in range(500):
            if self.node.sub is not None or not self.thread.is_alive():
                break
            time.sleep(0.002)
        return result

    def finish_request(self, result):
        self.thread.join(timeout=3)
        self.assertFalse(self.thread.is_alive())
        return result["response"]

    def test_advertises_fully_qualified_service(self):
        self.assertEqual(self.node._service_name, "/hsky_vlm_camera/describe_image")
        self.assertEqual(self.node._service.args[1], self.node._service_name)
        self.assertEqual(self.node.pub_topic, "/hsky_vlm_camera/result")

    def test_starts_without_subscriber_or_model(self):
        self.assertIsNone(self.node.sub)
        self.assertEqual(FakeEngine.init_count, 0)

    def test_prompt_capture_echo_image_and_model_reuse(self):
        result = self.start_request("What tools are visible?")
        self.assertIsNotNone(self.node.sub)
        self.assertEqual(self.node.sub.topic, "/husky/basket_camera/color/image")
        self.assertFalse(self.request("Second prompt").success)
        self.assertEqual(FakeEngine.init_count, 0)

        self.node.now = 100.15
        self.node._on_image(self.msg(99.99))  # Image before request is rejected.
        self.assertTrue(self.thread.is_alive())
        captured = self.msg(100.12)
        self.node._on_image(captured)
        response = self.finish_request(result)
        self.assertTrue(response.success)
        self.assertEqual(response.prompt, "What tools are visible?")
        self.assertEqual(response.image, captured)  # Exact original image message.
        self.assertIn("metal", response.answer)
        self.assertEqual(len(self.node.published), 1)
        vlm_result = self.node.published[0]
        self.assertEqual(vlm_result.image, captured)
        self.assertEqual(vlm_result.answer, response.answer)
        self.assertEqual(vlm_result.prompt, "What tools are visible?")
        self.assertTrue(vlm_result.result_id)
        self.assertEqual(FakeEngine.seen_prompts, ["What tools are visible?"])
        self.assertIsNone(self.node.sub)
        self.assertEqual(self.node.sub_destructions, 1)
        self.assertEqual(FakeEngine.init_count, 1)

        # Each request has a new subscriber, while model is loaded only once.
        result = self.start_request("Is it empty?")
        self.node.now = 100.3
        self.node._on_image(self.msg(100.28))
        self.assertTrue(self.finish_request(result).success)
        self.assertEqual(self.node.sub_creations, 2)
        self.assertEqual(FakeEngine.init_count, 1)
        self.assertEqual(FakeEngine.seen_prompts[-1], "Is it empty?")

    def test_blank_prompt_fails_without_subscription(self):
        response = self.request("  ")
        self.assertFalse(response.success)
        self.assertIn("INVALID_PROMPT", response.message)
        self.assertIsNone(self.node.sub)

    def test_timeout_unsubscribes_and_does_not_infer(self):
        self.node._limits = CaptureLimits(capture_timeout_seconds=0.03)
        result = self.start_request()
        response = self.finish_request(result)
        self.assertFalse(response.success)
        self.assertIn("CAPTURE_TIMEOUT", response.message)
        self.assertEqual(response.answer, "")
        self.assertIsNone(self.node.sub)
        self.assertEqual(FakeEngine.init_count, 0)
        self.assertEqual(self.node.published, [])

    def test_mismatched_clock_does_not_get_accepted(self):
        self.node._limits = CaptureLimits(capture_timeout_seconds=0.03)
        result = self.start_request()
        self.node.now = 100.2
        self.node._on_image(self.msg(4))
        response = self.finish_request(result)
        self.assertIn("before", response.message)
        self.assertFalse(response.success)

    def test_inference_exception_still_returns_original_image(self):
        class BrokenEngine:
            def __init__(self, config):
                pass

            def generate(self, image, prompt):
                raise RuntimeError("model failed")

        self.mod.HskyVLMEngine = BrokenEngine
        result = self.start_request()
        self.node.now = 100.1
        captured = self.msg(100.05)
        self.node._on_image(captured)
        response = self.finish_request(result)
        self.assertFalse(response.success)
        self.assertIn("INFERENCE_FAILED", response.message)
        self.assertIs(response.image, captured)
        self.assertIsNone(self.node.sub)

    def test_unsubscribe_failure_never_returns_success(self):
        result = self.start_request()
        self.node.destroy_subscription = lambda sub: False
        self.node.now = 100.1
        self.node._on_image(self.msg(100.05))
        response = self.finish_request(result)
        self.assertFalse(response.success)
        self.assertIn("UNSUBSCRIBE_FAILED", response.message)
        self.assertEqual(FakeEngine.init_count, 0)
        self.assertFalse(self.request().success)  # Subscriber still exists.
        self.node.destroy_subscription = lambda sub: True

    def test_shutdown_wakes_capture(self):
        result = self.start_request()
        self.node.close()
        response = self.finish_request(result)
        self.assertFalse(response.success)
        self.assertIsNone(self.node.sub)

    def test_busy_during_inference(self):
        pause_inference = threading.Event()
        FakeEngine.wait_on_generation = pause_inference
        result = self.start_request()
        self.node.now = 100.1
        self.node._on_image(self.msg(100.05))
        for _ in range(300):
            if FakeEngine.seen_prompts:
                break
            time.sleep(0.002)
        self.assertFalse(self.request("Overlap").success)
        pause_inference.set()
        self.assertTrue(self.finish_request(result).success)


if __name__ == "__main__":
    unittest.main()
