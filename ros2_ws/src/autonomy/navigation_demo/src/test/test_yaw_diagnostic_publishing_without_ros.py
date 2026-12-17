"""Exercise the actual ROS wrapper yaw publisher methods without importing ROS.

Only a method AST is extracted; this is to check Float64 payloads and peak reset
when ROS 2 is unavailable in the test environment.
"""
import ast
import math
from pathlib import Path
from typing import Optional


class Float64:
    def __init__(self):
        self.data = 0.0


class Publisher:
    def __init__(self):
        self.values = []

    def publish(self, message):
        self.values.append(message.data)


class FakeNode:
    def __init__(self):
        self._tracking_error_peak = None
        self._tracking_yaw_error_peak = None
        self._last_tracking_error_log_steady_ns = None
        self._tracking_error_publisher = Publisher()
        self._tracking_error_peak_publisher = Publisher()
        self._tracking_yaw_error_publisher = Publisher()
        self._tracking_yaw_error_peak_publisher = Publisher()


def _load_real_wrapper_method(name):
    file = Path(__file__).resolve().parents[1] / 'scripts/adaptive_pure_pursuit.py'
    root = ast.parse(file.read_text())
    node = next(n for n in root.body if isinstance(n, ast.ClassDef)
                and n.name == 'AdaptivePurePursuitNode')
    method = next(n for n in node.body if isinstance(n, ast.FunctionDef) and n.name == name)
    # Strip annotations so ROS-independent namespace needs no ROS imports.
    method = ast.FunctionDef(name=method.name, args=method.args,
                             body=method.body, decorator_list=[], returns=None,
                             type_comment=None)
    namespace = {'Float64': Float64, 'math': math, 'Optional': Optional}
    exec(compile(ast.fix_missing_locations(ast.Module(body=[method], type_ignores=[])),
                 str(file), 'exec'), namespace)
    return namespace[name]


_publish = _load_real_wrapper_method('_publish_tracking_yaw_metrics')
_reset = _load_real_wrapper_method('_reset_tracking_error_metrics')
FakeNode._publish_tracking_yaw_metrics = _publish


def test_current_signed_peak_absolute_and_unavailable():
    obj = FakeNode()
    obj._publish_tracking_yaw_metrics(-0.2)
    assert obj._tracking_yaw_error_publisher.values[-1] == -0.2
    assert obj._tracking_yaw_error_peak_publisher.values[-1] == 0.2
    obj._publish_tracking_yaw_metrics(+0.1)
    assert obj._tracking_yaw_error_publisher.values[-1] == 0.1
    assert obj._tracking_yaw_error_peak_publisher.values[-1] == 0.2
    obj._publish_tracking_yaw_metrics(None)
    assert math.isnan(obj._tracking_yaw_error_publisher.values[-1])
    assert obj._tracking_yaw_error_peak_publisher.values[-1] == 0.2
    obj._publish_tracking_yaw_metrics(-0.4)
    assert obj._tracking_yaw_error_peak_publisher.values[-1] == 0.4


def test_reset_clears_peak_and_publishes_nan():
    obj = FakeNode()
    obj._publish_tracking_yaw_metrics(0.3)
    _reset(obj)
    assert obj._tracking_yaw_error_peak is None
    assert math.isnan(obj._tracking_yaw_error_publisher.values[-1])
    assert math.isnan(obj._tracking_yaw_error_peak_publisher.values[-1])
