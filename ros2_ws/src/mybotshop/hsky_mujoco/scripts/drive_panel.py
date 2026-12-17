#!/usr/bin/env python3
"""Hold-to-drive controls inside the MuJoCo viewer."""

from functools import partial
import signal
import subprocess
import sys

from geometry_msgs.msg import Twist
from PyQt5.QtCore import QEvent, Qt, QTimer
from PyQt5.QtGui import QWindow
from PyQt5.QtWidgets import QApplication, QGridLayout, QLabel, QPushButton, QWidget
import rclpy
from rclpy.duration import Duration
from rclpy.signals import SignalHandlerOptions


# Magnitudes of the commanded forward speed (m/s) and yaw rate (rad/s).
LINEAR_SPEED = 0.160
ANGULAR_SPEED = 0.389
ARROWS = (Qt.Key_Up, Qt.Key_Down, Qt.Key_Left, Qt.Key_Right)


class DrivePanel(QWidget):
    def __init__(self, namespace, publish):
        super().__init__()
        self.setWindowTitle(f'Husky Drive — {namespace}')
        self.setFocusPolicy(Qt.StrongFocus)
        self.publish = publish
        self.keys = set()
        self.releasing = set()
        self.mouse_axes = (0, 0)
        self.command = Twist()
        self.repeat = QTimer(self)
        self.repeat.setInterval(50)
        self.repeat.timeout.connect(lambda: self.publish(self.command))

        grid = QGridLayout(self)
        grid.setContentsMargins(8, 6, 8, 6)
        grid.setSpacing(4)
        grid.addWidget(QLabel('Husky Drive'), 0, 0, 1, 3)
        for i, label in enumerate(('↖', '↑', '↗', '←', 'Stop', '→', '↙', '↓', '↘')):
            row, col = divmod(i, 3)
            button = QPushButton(label)
            button.setFocusPolicy(Qt.NoFocus)
            if label == 'Stop':
                button.setObjectName('stop')
                button.pressed.connect(partial(self.stop, True))
            else:
                button.pressed.connect(partial(self.set_mouse_axes, 1 - row, 1 - col))
                button.released.connect(partial(self.set_mouse_axes, 0, 0))
            grid.addWidget(button, row + 1, col)
        grid.addWidget(QLabel('Arrow keys  ·  Space to stop'), 4, 0, 1, 3)
        self.setStyleSheet("""
            QWidget { background: #1b232c; color: #dce5ee; font: 12px 'DejaVu Sans' }
            QPushButton { background: #364453; font-size: 21px; border: 0; min-width: 54px; min-height: 36px }
            QPushButton:hover { background: #4a6179 }
            QPushButton#stop { background: #864041; font-size: 13px; font-weight: bold }
            QPushButton:pressed, QPushButton#stop:pressed { background: #20789a }
        """)

    def set_mouse_axes(self, linear, angular):
        self.mouse_axes = (linear, angular)
        self.update_command()

    def keyPressEvent(self, event):
        key = event.key()
        if event.isAutoRepeat():
            return
        if key == Qt.Key_Space:
            self.stop(True)
        elif key in self.releasing:
            self.releasing.remove(key)
        elif key in ARROWS:
            self.keys.add(key)
            self.update_command()
        else:
            super().keyPressEvent(event)

    def keyReleaseEvent(self, event):
        if event.key() not in ARROWS:
            return super().keyReleaseEvent(event)
        if not event.isAutoRepeat():
            # X11 can report auto-repeat as an immediate release/press pair.
            self.releasing.add(event.key())
            QTimer.singleShot(5, self.finish_key_release)

    def finish_key_release(self):
        if self.keys & self.releasing:
            self.keys -= self.releasing
            self.update_command()
        self.releasing.clear()

    def update_command(self):
        linear = self.mouse_axes[0] + (Qt.Key_Up in self.keys) - (Qt.Key_Down in self.keys)
        angular = self.mouse_axes[1] + (Qt.Key_Left in self.keys) - (Qt.Key_Right in self.keys)
        self.command.linear.x = max(-1, min(1, linear)) * LINEAR_SPEED
        self.command.angular.z = max(-1, min(1, angular)) * ANGULAR_SPEED
        self.publish(self.command)
        if linear or angular:
            self.repeat.start()
        else:
            self.repeat.stop()

    def stop(self, explicit=False):
        self.keys.clear()
        self.mouse_axes = (0, 0)
        if explicit or self.repeat.isActive():
            self.update_command()

    def event(self, event):
        # A key released over the scene goes to MuJoCo instead of this panel.
        if event.type() in (QEvent.Leave, QEvent.WindowDeactivate, QEvent.Close):
            self.stop()
        return super().event(event)


def main():
    app = QApplication(sys.argv[:1])
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('drive_panel')
    try:
        publisher = node.create_publisher(Twist, 'mujoco_teleop/cmd_vel', 1)
        panel = DrivePanel(node.get_namespace(), publisher.publish)
        pid = node.declare_parameter('viewer_pid', 0).value
        if pid:
            window_id = subprocess.check_output([
                'xdotool', 'search', '--sync', '--onlyvisible', '--limit', '1', '--pid', str(pid),
            ], timeout=30)
            viewer = QWindow.fromWinId(int(window_id))
            panel.winId()  # Create the native child before showing it.
            panel.windowHandle().setParent(viewer)
            panel.move(6, 6)
        app.aboutToQuit.connect(panel.stop)
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda *_: app.quit())
        ros_events = QTimer()
        ros_events.timeout.connect(lambda: rclpy.spin_once(node, timeout_sec=0))
        ros_events.start(50)
        panel.show()
        app.exec_()
        publisher.wait_for_all_acked(Duration(seconds=0.25))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
