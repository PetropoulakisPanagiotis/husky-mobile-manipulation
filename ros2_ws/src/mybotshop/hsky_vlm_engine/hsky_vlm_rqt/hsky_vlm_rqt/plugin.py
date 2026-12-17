"""rqt panel for prompting HSKY VLM via its existing ROS 2 service.

The rqt-managed node is already spun by rqt's executor. The panel only checks
future completion from a Qt timer; it never spins ROS in the Qt UI thread.
"""
from __future__ import annotations

import time

from python_qt_binding.QtCore import Qt, QTimer
from python_qt_binding.QtGui import QImage, QPixmap
from python_qt_binding.QtWidgets import (
    QFormLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPushButton,
    QSizePolicy,
    QSplitter,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)
from rqt_gui_py.plugin import Plugin
from hsky_vlm_interfaces.srv import DescribeImage

from .image_format import prepare_image
from .validation import RequestValidationError, validate_request

DEFAULT_SERVICE = "/hsky_vlm_camera/describe_image"
DEFAULT_PROMPT = "Describe all visible objects inside the basket. Mention uncertainty."
SERVICE_TIMEOUT_SEC = 300.0


class _ImagePreview(QLabel):
    """Keep the image aspect ratio on panel resize, including high-res images."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self._source = None
        self.setAlignment(Qt.AlignCenter)
        self.setText("Returned camera image will appear here")
        self.setMinimumSize(260, 230)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def show_image(self, img: QImage) -> None:
        self._source = QPixmap.fromImage(img)
        self._refresh()

    def clear_image(self) -> None:
        self._source = None
        self.clear()
        self.setText("Returned camera image will appear here")

    def resizeEvent(self, event) -> None:
        super().resizeEvent(event)
        self._refresh()

    def _refresh(self) -> None:
        if self._source is not None and not self._source.isNull():
            self.setPixmap(self._source.scaled(
                self.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation
            ))


def ros_image_to_qimage(message) -> QImage:
    """Convert supported 8-bit ROS image types into detached Qt image memory."""
    prepared = prepare_image(message)
    fmt = getattr(QImage, prepared.qt_format)
    img = QImage(
        prepared.raw,
        prepared.width,
        prepared.height,
        prepared.step,
        fmt,
    ).copy()  # Deep copy: no lifetime dependency on ROS / temporary Python bytes.
    if img.isNull():
        raise ValueError("Qt could not decode the captured image")
    if prepared.swap_red_blue:
        img = img.rgbSwapped()
    return img


class HskyVLMRqtPlugin(Plugin):
    """Prompt -> DescribeImage service -> image, answer and status."""

    def __init__(self, context):
        super().__init__(context)
        self.setObjectName("HskyVLMRqtPlugin")
        # ROS node is provided and spun by rqt; do not call rclpy.init/spin here.
        self._node = context.node
        self._client = None
        self._future = None
        self._started_at = None
        self._closing = False

        self._widget = QWidget()
        self._widget.setObjectName("HskyVLMInspectionWidget")
        self._widget.setWindowTitle("HSKY VLM Inspection")
        self._widget.setMinimumSize(650, 490)
        outer = QVBoxLayout(self._widget)

        form = QFormLayout()
        self._service_input = QLineEdit(DEFAULT_SERVICE)
        self._service_input.setToolTip("Name of the DescribeImage ROS 2 service")
        form.addRow("Service name:", self._service_input)
        self._prompt_input = QTextEdit()
        self._prompt_input.setPlainText(DEFAULT_PROMPT)
        self._prompt_input.setPlaceholderText("Enter a question for the VLM...")
        self._prompt_input.setMinimumHeight(70)
        self._prompt_input.setMaximumHeight(140)
        form.addRow("Prompt:", self._prompt_input)
        outer.addLayout(form)

        buttons = QHBoxLayout()
        self._run_button = QPushButton("Run inspection")
        self._run_button.clicked.connect(self._send_request)
        buttons.addWidget(self._run_button)
        self._clear_button = QPushButton("Clear result")
        self._clear_button.clicked.connect(self._clear_result)
        buttons.addWidget(self._clear_button)
        buttons.addStretch()
        outer.addLayout(buttons)

        self._status = QLabel("Idle")
        self._status.setWordWrap(True)
        self._message = QLabel("No inspection requested")
        self._message.setWordWrap(True)
        outer.addWidget(self._status)
        outer.addWidget(self._message)

        result = QSplitter(Qt.Horizontal)
        self._image = _ImagePreview()
        result.addWidget(self._image)
        right = QWidget()
        right_layout = QVBoxLayout(right)
        right_layout.addWidget(QLabel("VLM answer"))
        self._answer = QTextEdit()
        self._answer.setReadOnly(True)
        self._answer.setPlaceholderText("The answer will appear after inference finishes")
        right_layout.addWidget(self._answer)
        result.addWidget(right)
        result.setStretchFactor(0, 1)
        result.setStretchFactor(1, 1)
        outer.addWidget(result, 1)

        self._poll_timer = QTimer(self._widget)
        self._poll_timer.setInterval(100)
        self._poll_timer.timeout.connect(self._poll_future)

        if context.serial_number() > 1:
            self._widget.setWindowTitle(
                f"HSKY VLM Inspection ({context.serial_number()})"
            )
        context.add_widget(self._widget)

    def _set_status(self, status: str, message: str) -> None:
        self._status.setText("Status: " + status)
        self._message.setText("Message: " + message)

    def _send_request(self) -> None:
        if self._closing or self._future is not None:
            return
        try:
            service_name, prompt = validate_request(
                self._service_input.text(), self._prompt_input.toPlainText()
            )
        except RequestValidationError as exc:
            self._set_status("Invalid request", str(exc))
            return

        try:
            client = self._node.create_client(DescribeImage, service_name)
            if not client.service_is_ready():
                self._node.destroy_client(client)
                self._set_status("Unavailable", "Start the camera node and retry: " + service_name)
                return
            request = DescribeImage.Request()
            request.prompt = prompt
            future = client.call_async(request)
        except Exception as exc:
            if 'client' in locals():
                try:
                    self._node.destroy_client(client)
                except Exception:
                    pass
            self._set_status("Failed", f"Service call failed: {type(exc).__name__}: {exc}")
            return

        self._client = client
        self._future = future
        self._started_at = time.monotonic()
        self._run_button.setEnabled(False)
        self._service_input.setEnabled(False)
        self._prompt_input.setReadOnly(True)
        self._answer.clear()
        self._image.clear_image()
        self._set_status("Waiting", "Request accepted by the client; waiting for service result")
        self._poll_timer.start()

    def _poll_future(self) -> None:
        if self._future is None:
            self._poll_timer.stop()
            return
        if self._future.done():
            future = self._future
            self._cleanup_pending()
            try:
                reply = future.result()
                if reply is None:
                    raise RuntimeError("The service returned no response")
                self._answer.setPlainText(reply.answer)
                message = reply.message
                if reply.image.width and reply.image.height and reply.image.data:
                    try:
                        self._image.show_image(ros_image_to_qimage(reply.image))
                    except Exception as exc:
                        message += f"; image preview error: {exc}"
                self._set_status(
                    "Succeeded (description only)" if reply.success else "Failed",
                    message,
                )
            except Exception as exc:
                self._set_status("Failed", f"ROS service error: {type(exc).__name__}: {exc}")
        elif time.monotonic() - self._started_at >= SERVICE_TIMEOUT_SEC:
            self._cleanup_pending()
            self._set_status(
                "Timed out",
                "Client stopped waiting after 300 s; server inference may still be running",
            )
        else:
            elapsed = int(time.monotonic() - self._started_at)
            self._status.setText(f"Status: Waiting for capture/inference ({elapsed} s)")

    def _cleanup_pending(self) -> None:
        self._poll_timer.stop()
        self._future = None
        self._started_at = None
        if self._client is not None:
            try:
                self._node.destroy_client(self._client)
            except Exception:
                pass
            self._client = None
        self._run_button.setEnabled(not self._closing)
        self._service_input.setEnabled(not self._closing)
        self._prompt_input.setReadOnly(self._closing)

    def _clear_result(self) -> None:
        self._answer.clear()
        self._image.clear_image()
        if self._future is None:
            self._set_status("Idle", "No inspection requested")

    def save_settings(self, plugin_settings, instance_settings) -> None:
        instance_settings.set_value("service_name", self._service_input.text())
        instance_settings.set_value("prompt", self._prompt_input.toPlainText())

    def restore_settings(self, plugin_settings, instance_settings) -> None:
        self._service_input.setText(
            instance_settings.value("service_name", DEFAULT_SERVICE)
        )
        self._prompt_input.setPlainText(
            instance_settings.value("prompt", DEFAULT_PROMPT)
        )

    def shutdown_plugin(self) -> None:
        self._closing = True
        self._cleanup_pending()
