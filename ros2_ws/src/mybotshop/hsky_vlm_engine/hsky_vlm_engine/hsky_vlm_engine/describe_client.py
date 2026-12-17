"""Simple CLI client: send one prompt and optionally save the returned raw image."""

from __future__ import annotations

import argparse
from pathlib import Path

import cv2
import rclpy
from cv_bridge import CvBridge
from hsky_vlm_interfaces.srv import DescribeImage
from rclpy.node import Node


def main() -> None:
    parser = argparse.ArgumentParser(description="Call the Husky VLM image service")
    parser.add_argument("--prompt", required=True, help="Question for the VLM")
    parser.add_argument("--save-image", type=Path, default=None)
    parser.add_argument("--service", default="/hsky_vlm_camera/describe_image")
    parser.add_argument("--timeout", type=float, default=300.0)
    args = parser.parse_args()
    if not args.prompt.strip() or args.timeout <= 0:
        parser.error("--prompt must be nonempty and --timeout must be positive")

    rclpy.init()
    node = Node("hsky_vlm_describe_client")
    try:
        client = node.create_client(DescribeImage, args.service)
        if not client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("Service unavailable: " + args.service)
        request = DescribeImage.Request()
        request.prompt = args.prompt
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=args.timeout)
        if not future.done():
            # A client timeout does not cancel a running service/server inference.
            raise TimeoutError("Client timeout (server operation may still be running)")
        reply = future.result()  # Raises if the service failed at the ROS level.
        if reply is None:
            raise RuntimeError("Service returned no response")
        print("Success:", reply.success)
        print("Message:", reply.message)
        print("Prompt:", reply.prompt)
        print("Answer:", reply.answer)
        print("Captured image:", reply.image.width, "x", reply.image.height,
              "encoding=", reply.image.encoding)
        if args.save_image and reply.image.data:
            bgr = CvBridge().imgmsg_to_cv2(reply.image, desired_encoding="bgr8")
            args.save_image.parent.mkdir(parents=True, exist_ok=True)
            if not cv2.imwrite(str(args.save_image), bgr):
                raise OSError("Could not save image: " + str(args.save_image))
            print("Saved:", args.save_image)
        if not reply.success:
            raise RuntimeError(reply.message)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
