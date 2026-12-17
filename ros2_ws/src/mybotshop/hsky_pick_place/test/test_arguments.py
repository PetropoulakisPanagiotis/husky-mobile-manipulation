"""Input errors must stop at argparse, before opening any controller connection."""
import subprocess

import pytest


@pytest.mark.parametrize('args', [
    ['--backend', 'unknown', '--resume-place', '--place-in-basket'],
    ['--namespace', 'bad robot', '--pick', '.48', '0', '.10', '--place-in-basket'],
    ['--resume-place', '--pick', '.48', '0', '.10', '--place-in-basket'],
    ['--resume-place', '--place-in-basket', '--place', '0', '0', '0'],
])
def test_reject_invalid_input(args):
    result = subprocess.run(['ros2', 'run', 'hsky_pick_place', 'pick_place', *args],
                            text=True, capture_output=True, timeout=10)
    assert result.returncode == 2, result.stderr
    assert 'error:' in result.stderr
    assert 'Traceback' not in result.stderr
