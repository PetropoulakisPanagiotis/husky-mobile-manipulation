"""Verify combined axes and the stop behavior of the MuJoCo teleop panel."""

import os
from pathlib import Path
import runpy

from PyQt5.QtCore import QEvent, Qt
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication, QPushButton, QWidget
import pytest


@pytest.fixture(scope='module')
def app():
    os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
    return QApplication.instance() or QApplication([])


def test_drive_panel_commands_and_stops(app):
    gui = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'scripts/drive_panel.py'))
    samples = []
    panel = gui['DrivePanel']('/test', lambda msg: samples.append((msg.linear.x, msg.angular.z)))
    forward, left = gui['LINEAR_SPEED'], gui['ANGULAR_SPEED']
    panel.show()
    panel.activateWindow()
    app.processEvents()
    assert not samples

    QTest.keyPress(panel, Qt.Key_Up)
    QTest.keyPress(panel, Qt.Key_Left)
    assert samples[-1] == (forward, left)
    count = len(samples)
    QTest.qWait(120)
    assert len(samples) > count and samples[-1] == (forward, left)
    QTest.keyRelease(panel, Qt.Key_Up)
    QTest.qWait(20)
    assert samples[-1] == (0, left)
    QTest.keyRelease(panel, Qt.Key_Left)
    QTest.qWait(20)
    assert samples[-1] == (0, 0)

    QTest.keyPress(panel, Qt.Key_Up)
    QTest.keyPress(panel, Qt.Key_Right)
    assert samples[-1] == (forward, -left)
    QTest.keyRelease(panel, Qt.Key_Right)
    QTest.qWait(20)
    assert samples[-1] == (forward, 0)
    QTest.keyRelease(panel, Qt.Key_Up)
    QTest.qWait(20)
    assert samples[-1] == (0, 0)

    QTest.keyPress(panel, Qt.Key_Down)
    QTest.keyPress(panel, Qt.Key_Right)
    assert samples[-1] == (-forward, -left)
    QTest.keyClick(panel, Qt.Key_Space)
    assert samples[-1] == (0, 0)
    QTest.keyRelease(panel, Qt.Key_Down)
    QTest.keyRelease(panel, Qt.Key_Right)

    buttons = {button.text(): button for button in panel.findChildren(QPushButton)}
    for label, expected in [('↗', (forward, -left)), ('↙', (-forward, left))]:
        QTest.mousePress(buttons[label], Qt.LeftButton)
        assert samples[-1] == expected
        QTest.mouseRelease(buttons[label], Qt.LeftButton)
        assert samples[-1] == (0, 0)
    QTest.keyPress(panel, Qt.Key_Up)
    QTest.mouseClick(buttons['Stop'], Qt.LeftButton)
    # A held key can repeat after Stop, before the operator actually lets go.
    QTest.keyRelease(panel, Qt.Key_Up)
    QTest.keyPress(panel, Qt.Key_Up)
    QTest.qWait(20)
    assert samples[-1] == (0, 0)
    QTest.keyRelease(panel, Qt.Key_Up)
    QTest.qWait(20)

    QTest.keyPress(panel, Qt.Key_Left)
    other = QWidget()
    other.show()
    other.activateWindow()
    app.processEvents()
    assert samples[-1] == (0, 0)
    panel.activateWindow()
    QTest.keyRelease(panel, Qt.Key_Left)
    count = len(samples)
    QTest.qWait(150)
    assert len(samples) == count  # An idle panel must yield the mux to other sources.

    QTest.keyPress(panel, Qt.Key_Up)
    app.sendEvent(panel, QEvent(QEvent.Leave))
    assert samples[-1] == (0, 0)
    QTest.mousePress(buttons['↑'], Qt.LeftButton)
    assert samples[-1] == (forward, 0)
    panel.close()
    assert samples[-1] == (0, 0)
    other.close()
