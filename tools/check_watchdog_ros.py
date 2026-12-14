#!/usr/bin/env python3
"""Verify command expiration over the live ROS interface on an isolated domain."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import time

from geometry_msgs.msg import Twist, TwistStamped
import rclpy

from gazebo_benchmark import stop


def main(output: Path):
    os.environ["ROS_DOMAIN_ID"] = os.getenv("WATCHDOG_TEST_DOMAIN_ID", "71")
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node("command_expiration_probe")
    publisher = node.create_publisher(TwistStamped, "navigation/cmd_candidate", 1)
    observed = []

    def observe(message):
        observed.append((time.monotonic(), message.linear.x, message.angular.z))

    subscription = node.create_subscription(Twist, "cmd_vel", observe, 10)
    with (output / "watchdog.log").open("w", encoding="utf-8") as log:
        worker = subprocess.Popen(["ros2", "run", "mobile_navigation", "watchdog"],
                                  stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            limit = time.monotonic() + 5
            while time.monotonic() < limit and (publisher.get_subscription_count() < 1 or not observed):
                rclpy.spin_once(node, timeout_sec=.05)
            if publisher.get_subscription_count() != 1 or not observed:
                raise RuntimeError("watchdog endpoint discovery failed")
            message = TwistStamped()
            message.header.frame_id = "base_link"
            message.header.stamp = node.get_clock().now().to_msg()
            message.twist.linear.x = .2
            started = time.monotonic()
            publisher.publish(message)
            while time.monotonic() - started < .65:
                rclpy.spin_once(node, timeout_sec=.03)
            moving = next((t for t, v, _ in observed if t >= started and v > .1), None)
            stopped = next((t for t, v, w in observed if moving is not None and t > moving and
                            v == 0. and w == 0.), None)
            interval = stopped - started if stopped is not None else None
            passed = interval is not None and .255 <= interval <= .40
            record = {"passed": passed, "timeout_config_s": .28, "observed_elapsed_wall_s": interval,
                      "command_samples": [[t - started, v, w] for t, v, w in observed if t >= started]}
            (output / "watchdog.json").write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")
            print(json.dumps({k: v for k, v in record.items() if k != "command_samples"}))
        finally:
            stop(worker)
            node.destroy_subscription(subscription)
            node.destroy_node()
            rclpy.try_shutdown()
    raise SystemExit(0 if passed else 1)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="Directory for the watchdog trace and ROS log")
    main(parser.parse_args().output)
