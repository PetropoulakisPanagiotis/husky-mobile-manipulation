"""Diagnose ROS graph visibility for the HSKY VLM camera DescribeImage service.

This does not load the VLM, subscribe to images, or execute inference.
"""

from __future__ import annotations

import argparse
import os
import sys

import rclpy
from rclpy.node import Node

SERVICE = "/hsky_vlm_camera/describe_image"
SERVICE_TYPE = "hsky_vlm_interfaces/srv/DescribeImage"


def main() -> None:
    parser = argparse.ArgumentParser(description="Check HSKY ROS 2 VLM service discovery")
    parser.add_argument("--service", default=SERVICE)
    parser.add_argument("--timeout", type=float, default=5.0)
    options = parser.parse_args()
    if not options.service.startswith("/") or options.timeout <= 0:
        parser.error("--service must be absolute and --timeout must be positive")

    print("Python:", sys.executable)
    for key in (
        "ROS_DISTRO", "ROS_DOMAIN_ID", "RMW_IMPLEMENTATION", "ROS_LOCALHOST_ONLY",
        "ROS_AUTOMATIC_DISCOVERY_RANGE", "ROS_STATIC_PEERS", "ROS_NAMESPACE"
    ):
        print(key + ":", os.environ.get(key, "<unset>"))

    try:
        from hsky_vlm_interfaces.srv import DescribeImage
        print("Interface import: OK (" + SERVICE_TYPE + ")")
    except (ImportError, AttributeError) as exc:
        print("Interface import FAILED:", exc)
        print("Build and source hsky_vlm_interfaces in this shell.")
        raise SystemExit(2) from exc

    rclpy.init()
    node = Node("hsky_vlm_service_checker")
    try:
        client = node.create_client(DescribeImage, options.service)
        print("Checking:", options.service)
        visible = client.wait_for_service(timeout_sec=options.timeout)
        print("Client can discover service:", "YES" if visible else "NO")
        print("Visible VLM-related ROS nodes:")
        names = sorted(
            (ns.rstrip("/") + "/" + name)
            for name, ns in node.get_node_names_and_namespaces()
            if "hsky" in name.lower() or "vlm" in name.lower()
        )
        for name in names:
            print("  " + name)
        if not names:
            print("  <none>")
        print("Visible describe_image services:")
        matches = [
            (name, types) for name, types in node.get_service_names_and_types()
            if "describe_image" in name.lower()
        ]
        for name, types in matches:
            print("  " + name + " [" + ", ".join(types) + "]")
        if not matches:
            print("  <none>")
        if not visible:
            print("Check that the server stays running; compare ROS_DOMAIN_ID, ")
            print("RMW_IMPLEMENTATION and ROS discovery settings in both terminals.")
            raise SystemExit(1)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
