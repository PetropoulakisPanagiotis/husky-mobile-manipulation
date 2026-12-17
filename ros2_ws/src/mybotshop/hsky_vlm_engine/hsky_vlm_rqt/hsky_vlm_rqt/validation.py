"""Qt-free input validation for service calls."""
from __future__ import annotations

import re

# Fully qualified, valid ROS 2 service name with no repeated separators.
_SERVICE_NAME = re.compile(r"^/[A-Za-z_][A-Za-z_0-9]*(?:/[A-Za-z_][A-Za-z_0-9]*)*$")


class RequestValidationError(ValueError):
    """Invalid GUI service name or prompt."""


def validate_request(service_name: str, prompt: str) -> tuple[str, str]:
    service_name = service_name.strip()
    prompt = prompt.strip()
    if not _SERVICE_NAME.fullmatch(service_name):
        raise RequestValidationError("Enter a fully qualified ROS 2 service name, e.g. /hsky_vlm_camera/describe_image")
    if not prompt:
        raise RequestValidationError("Prompt must not be empty")
    if len(prompt) > 4096:
        raise RequestValidationError("Prompt exceeds the server's default 4096-character limit")
    return service_name, prompt
