#!/usr/bin/env python3
import argparse

import rclpy
from std_srvs.srv import Trigger


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("action", choices=("drop_cone",))
    parser.add_argument("--timeout", type=float, default=10.0)
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = rclpy.create_node("payload_servo_check")
    service = f"/payload/{args.action}"
    client = node.create_client(Trigger, service)
    if not client.wait_for_service(timeout_sec=args.timeout):
        parser.error(f"{service} unavailable; start payload_node.py with backend:=jetson_gpio")
    future = client.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=args.timeout)
    response = future.result()
    if response is None:
        parser.error(f"{service} timed out")
    print(f"{service}: success={response.success} message={response.message}")
    node.destroy_node()
    rclpy.shutdown()
    if not response.success:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
