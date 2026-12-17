import unittest

from hsky_vlm_engine.capture_policy import CaptureLimits, validate_image_stamp


class TestCapturePolicy(unittest.TestCase):
    def setUp(self):
        self.limits = CaptureLimits()

    def valid(self, stamp, trigger=100.0, now=100.2):
        sec = int(stamp)
        nanos = int(round((stamp - sec) * 1e9))
        return validate_image_stamp(
            stamp_sec=sec,
            stamp_nanosec=nanos,
            trigger_ros_seconds=trigger,
            now_ros_seconds=now,
            limits=self.limits,
        )

    def test_accept_after_trigger(self):
        self.assertIsNone(self.valid(100.1))

    def test_reject_old_even_if_received_after_trigger(self):
        self.assertIn("before", self.valid(99.9))

    def test_reject_uninitialized_header(self):
        self.assertIn("uninitialized", self.valid(0))

    def test_reject_future_stamp(self):
        self.assertIn("ahead", self.valid(102.0))

    def test_reject_stale_stamp(self):
        self.assertIn("old", self.valid(100.01, trigger=100.0, now=103.0))

    def test_reject_invalid_nanoseconds(self):
        self.assertIn("invalid", validate_image_stamp(
            stamp_sec=100, stamp_nanosec=1_000_000_000,
            trigger_ros_seconds=100, now_ros_seconds=100,
            limits=self.limits,
        ))

    def test_reject_invalid_limits(self):
        for kwargs in (
            {"capture_timeout_seconds": 0},
            {"max_image_age_seconds": -1},
            {"max_future_skew_seconds": float("nan")},
        ):
            with self.subTest(kwargs=kwargs):
                with self.assertRaises(ValueError):
                    CaptureLimits(**kwargs)


if __name__ == "__main__":
    unittest.main()
