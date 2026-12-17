import signal
from unittest.mock import Mock

import pytest

from hsky_common import node_shutdown


@pytest.mark.parametrize('failure', [False, True])
def test_stop_runs_while_context_and_node_are_alive(monkeypatch, failure):
    events = []
    handlers = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM)}
    ros = Mock()
    ros.ok.return_value = True
    ros.try_shutdown.side_effect = lambda: events.append('shutdown')
    monkeypatch.setattr(node_shutdown, 'rclpy', ros)
    node = Mock()
    node.destroy_node.side_effect = lambda: events.append('destroy')
    executor = Mock()
    executor.shutdown.side_effect = lambda: events.append('executor')
    monkeypatch.setattr(node_shutdown, 'SingleThreadedExecutor', lambda: executor)

    def spin_once(timeout_sec):
        signal.getsignal(signal.SIGTERM)(signal.SIGTERM, None)
        if failure:
            raise RuntimeError('spin failed')

    executor.spin_once.side_effect = spin_once
    try:
        node_shutdown.run_ros_node(lambda: node, before_shutdown=lambda _: events.append('stop'))
        assert not failure
    except RuntimeError as error:
        assert failure and str(error) == 'spin failed'
    assert events == ['executor', 'stop', 'destroy', 'shutdown']
    assert all(signal.getsignal(sig) == handler for sig, handler in handlers.items())
