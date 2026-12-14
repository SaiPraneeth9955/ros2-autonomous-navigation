#!/usr/bin/env python3
"""Record live ROS 2 telemetry and check a Gazebo navigation outcome."""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
from statistics import median
import time

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path as PathMsg
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from nav_experiments.metrics import heading_rmse, interpolation, path_length, percentile, position_rmse


def stamp(msg) -> float:
    return msg.sec + msg.nanosec * 1e-9


def odom_row(msg: Odometry) -> tuple[float, float, float, float]:
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    return (stamp(msg.header.stamp), p.x, p.y,
            math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y*q.y + q.z*q.z)))


class Probe(Node):
    def __init__(self, args, writer):
        super().__init__("navigation_probe")
        self.args = args
        self.writer = writer
        self.origin = time.monotonic()
        self.last_sim_clock = 0.
        self.streams = {}
        self.series = {key: {} for key in ("truth", "wheel", "ekf")}
        self.transforms = set()
        self.status = ""
        self.valid_sensor_frames = set()
        self.path_size = None
        self.terminal_started = None
        self.moving_before_terminal = False
        self.moving_after_terminal = False
        self.zeros_after_terminal = 0
        self.scan_breach_clock = None
        self.stop_clock = None
        self.terminal_clock = None
        self.terminal_scan_range = None
        self.candidate_times = []
        self.timing_samples = {}
        self.sensor_stamps = {}
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(Clock, "/clock", self.clock_callback, qos_profile_sensor_data)
        for name, topic in (("truth", "/evaluation/ground_truth"), ("wheel", "/odometry/wheel"),
                            ("ekf", "/odometry/filtered")):
            self.create_subscription(Odometry, topic, lambda msg, key=name: self.odometry(msg, key),
                                     qos_profile_sensor_data)
        self.create_subscription(TwistStamped, "/navigation/cmd_candidate", self.candidate, 10)
        self.create_subscription(DiagnosticArray, "/navigation/control_timing", self.control_timing,
                                 qos_profile_sensor_data)
        self.create_subscription(Twist, "/cmd_vel", self.command, 10)
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/navigation/status", self.set_status, retained)
        self.create_subscription(PathMsg, "/navigation/path", self.path, retained)
        self.create_subscription(OccupancyGrid, "/navigation/grid", self.grid, retained)
        self.create_subscription(Imu, "/sensors/imu", self.imu, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/sensors/scan", self.scan, qos_profile_sensor_data)
        self.create_subscription(Image, "/sensors/camera/image_raw", self.image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, "/sensors/camera/camera_info", self.camera_info,
                                 qos_profile_sensor_data)
        self.create_subscription(JointState, "/joint_states", self.joint, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/sim/wheel", self.encoder, qos_profile_sensor_data)
        self.create_subscription(Imu, "/sim/imu", self.raw_imu, qos_profile_sensor_data)

    def record(self, name, t, *payload):
        self.writer.writerow((time.monotonic() - self.origin, name, t, *payload))
        self.streams[name] = self.streams.get(name, 0) + 1

    def clock_callback(self, msg):
        self.last_sim_clock = stamp(msg.clock)
        self.record("clock", self.last_sim_clock)

    def odometry(self, msg, key):
        row = odom_row(msg)
        if msg.header.frame_id != "odom" or msg.child_frame_id != "base_link":
            self.record(key + "_invalid_frame", row[0], msg.header.frame_id, msg.child_frame_id)
            return
        if not all(map(math.isfinite, row)):
            return
        self.series[key][row[0]] = row
        self.record(key, *row)

    def sensor_stamp(self, name, t):
        stamps = self.sensor_stamps.setdefault(name, [])
        if not stamps or t > stamps[-1]:
            stamps.append(t)

    def encoder(self, msg):
        t = stamp(msg.header.stamp)
        self.sensor_stamp("encoder", t)
        u = msg.twist.twist
        self.record("encoder", t, u.linear.x, u.angular.z, msg.header.frame_id)

    def raw_imu(self, msg):
        t = stamp(msg.header.stamp)
        self.sensor_stamp("raw_imu", t)
        q = msg.orientation
        self.record("raw_imu", t, q.z, q.w, msg.angular_velocity.z)
        self.record("raw_imu_attitude", t,
                    math.atan2(2 * (q.w*q.x + q.y*q.z), 1 - 2 * (q.x*q.x + q.y*q.y)),
                    math.asin(max(-1., min(1., 2 * (q.w*q.y - q.z*q.x)))))

    def path(self, msg):
        if msg.header.frame_id == "odom":
            self.path_size = len(msg.poses)
            self.record("path", stamp(msg.header.stamp), self.path_size)
            for entry in msg.poses:
                self.record("waypoint", stamp(msg.header.stamp),
                            entry.pose.position.x, entry.pose.position.y)

    def grid(self, msg):
        if msg.header.frame_id == "odom" and msg.info.width * msg.info.height == len(msg.data):
            self.record("grid", stamp(msg.header.stamp), msg.info.width, msg.info.height)

    def imu(self, msg):
        if msg.header.frame_id == "imu_link" and stamp(msg.header.stamp) > 0:
            self.valid_sensor_frames.add("imu")
        t = stamp(msg.header.stamp)
        self.sensor_stamp("imu", t)
        self.record("imu", t, msg.orientation.z, msg.orientation.w, msg.angular_velocity.z)

    def scan(self, msg):
        if msg.header.frame_id == "laser_link" and msg.ranges and stamp(msg.header.stamp) > 0:
            self.valid_sensor_frames.add("scan")
        forward = [r for i, r in enumerate(msg.ranges)
                   if abs(msg.angle_min + i * msg.angle_increment) <= .5 and not math.isnan(r)]
        nearest = min(forward, default=math.inf)
        if nearest < .48 and self.scan_breach_clock is None and self.moving_before_terminal:
            self.scan_breach_clock = stamp(msg.header.stamp)
        self.terminal_scan_range = nearest
        t = stamp(msg.header.stamp)
        self.sensor_stamp("scan", t)
        self.record("scan", t, nearest)

    def image(self, msg):
        if (msg.header.frame_id == "camera_optical_frame" and stamp(msg.header.stamp) > 0 and
                msg.width > 0 and msg.height > 0 and msg.step >= msg.width * 3 and
                len(msg.data) >= msg.height * msg.step and msg.encoding in ("rgb8", "bgr8")):
            self.valid_sensor_frames.add("camera")
        t = stamp(msg.header.stamp)
        self.sensor_stamp("camera", t)
        self.record("camera", t, msg.width, msg.height, msg.encoding)

    def camera_info(self, msg):
        if msg.header.frame_id == "camera_optical_frame" and msg.k[0] > 0:
            self.valid_sensor_frames.add("camera_info")
        self.record("camera_info", stamp(msg.header.stamp), msg.k[0])

    def joint(self, msg):
        if {"left_wheel_joint", "right_wheel_joint"}.issubset(msg.name):
            self.valid_sensor_frames.add("joints")
        self.record("joints", stamp(msg.header.stamp), len(msg.name))

    def candidate(self, msg):
        t = stamp(msg.header.stamp)
        self.candidate_times.append((time.monotonic(), t))
        self.record("candidate", t, msg.twist.linear.x, msg.twist.angular.z)

    def control_timing(self, msg):
        t = stamp(msg.header.stamp)
        for status in msg.status:
            for item in status.values:
                measured = float(item.value)
                if math.isfinite(measured):
                    self.timing_samples.setdefault(item.key, []).append(measured)
                    self.record("control_timing", t, item.key, measured)

    def command(self, msg):
        moving = abs(msg.linear.x) > 1e-5 or abs(msg.angular.z) > 1e-5
        if self.terminal_started is None:
            self.moving_before_terminal |= moving
        else:
            if time.monotonic() - self.terminal_started >= .20:
                self.moving_after_terminal |= moving
            self.zeros_after_terminal += int(not moving)
        if moving:
            self.stop_clock = None
        elif self.scan_breach_clock is not None and self.stop_clock is None:
            self.stop_clock = self.last_sim_clock
        self.record("command", self.last_sim_clock, msg.linear.x, msg.angular.z)

    def set_status(self, msg):
        self.status = msg.data
        self.record("status", self.last_sim_clock, self.status)
        if self.status == self.args.expect and self.terminal_started is None:
            self.terminal_started = time.monotonic()
            self.terminal_clock = self.last_sim_clock

    def ready(self):
        for frame in ("base_link", "imu_link", "laser_link", "camera_optical_frame", "left_wheel", "right_wheel"):
            if frame in self.transforms:
                continue
            try:
                transform = self.buffer.lookup_transform("odom", frame, Time())
                self.transforms.add(frame)
                point = transform.transform.translation
                self.record(f"tf_odom_to_{frame}", stamp(transform.header.stamp), point.x, point.y, point.z)
            except TransformException:
                pass
        return (len(self.transforms) == 6 and
                {"imu", "scan", "camera", "camera_info", "joints"} <= self.valid_sensor_frames and
                all(self.streams.get(k, 0) for k in ("clock", "grid", "path", "ekf", "wheel", "truth",
                                                    "candidate", "command", "encoder", "raw_imu",
                                                    "control_timing")))

    def report(self, validated):
        result = dict(expected=self.args.expect, outcome=self.status or "no_status",
                      validated=validated, streams=self.streams, transforms=sorted(self.transforms),
                      sensor_frames=sorted(self.valid_sensor_frames), path_size=self.path_size,
                      terminal_clock_s=self.terminal_clock, zeros_after_terminal=self.zeros_after_terminal)
        result["nodes"] = sorted(self.get_node_names())
        result["topic_types"] = dict(self.get_topic_names_and_types())
        truth = sorted(self.series["truth"].values())
        stamps = [row[0] for row in truth]
        for key in ("wheel", "ekf"):
            aligned = [(a, b[1:]) for t, b in sorted(self.series[key].items())
                       if (a := interpolation(truth, stamps, t)) is not None]
            if aligned:
                reference, estimate = zip(*aligned)
                result.update({f"{key}_aligned_samples": len(aligned),
                               f"{key}_rmse_m": position_rmse(reference, estimate),
                               f"{key}_heading_rmse_rad": heading_rmse(reference, estimate)})
        if truth:
            result["truth_traveled_m"] = path_length([row[1:] for row in truth])
            if self.args.goal:
                result["truth_final_goal_error_m"] = math.hypot(truth[-1][1] - self.args.goal[0],
                                                               truth[-1][2] - self.args.goal[1])
        if self.stop_clock is not None and self.scan_breach_clock is not None:
            result["observed_scan_to_zero_sim_s"] = self.stop_clock - self.scan_breach_clock
        if len(self.candidate_times) >= 2:
            for column, key in ((0, "wall"), (1, "sim")):
                periods = [b[column] - a[column] for a, b in zip(self.candidate_times, self.candidate_times[1:])
                           if b[column] > a[column]]
                if periods:
                    result[f"control_candidate_median_period_{key}_ms"] = 1000 * median(periods)
                    result[f"control_candidate_p95_period_{key}_ms"] = 1000 * percentile(periods, .95)
        result["control_timing"] = {}
        for key, values in self.timing_samples.items():
            summary = dict(count=len(values), median=median(values), p95=percentile(values, .95))
            if key == "deadline_missed":
                summary["misses"] = int(sum(values))
            result["control_timing"][key] = summary
        result["sensor_cadence_sim_hz"] = {}
        for key, values in {**self.sensor_stamps, "ekf": sorted(self.series["ekf"])}.items():
            if len(values) > 1:
                periods = [b - a for a, b in zip(values, values[1:])]
                result["sensor_cadence_sim_hz"][key] = 1 / median(periods)
                result[f"{key}_max_stamp_gap_s"] = max(periods)
        result["wall_s"] = time.monotonic() - self.origin
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--timeout", type=float, default=120)
    parser.add_argument("--sim-timeout", type=float, default=90)
    parser.add_argument("--expect", choices=("reached", "proximity", "blocked"), default="reached")
    parser.add_argument("--goal", nargs=2, type=float)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    with (args.output / "telemetry.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("receive_wall_s", "stream", "stamp_sim_s", "value_1", "value_2", "value_3"))
        node = Probe(args, writer)
        validated = False
        next_check = node.origin
        simulation_start = None
        try:
            while rclpy.ok() and time.monotonic() - node.origin < args.timeout:
                rclpy.spin_once(node, timeout_sec=.2)
                if time.monotonic() < next_check:
                    continue
                next_check = time.monotonic() + .1
                if simulation_start is None and node.series["truth"]:
                    simulation_start = min(node.series["truth"])
                if simulation_start is not None and node.last_sim_clock - simulation_start >= args.sim_timeout:
                    break
                if not node.ready() or node.terminal_started is None:
                    continue
                if time.monotonic() - node.terminal_started < .65 or node.zeros_after_terminal < 3:
                    continue
                expects_motion = args.expect != "blocked"
                no_motion_at_end = not node.moving_after_terminal
                final_valid = True
                if args.expect == "reached" and args.goal:
                    last = node.series["truth"][max(node.series["truth"])]
                    final_valid = math.hypot(last[1] - args.goal[0], last[2] - args.goal[1]) <= .22
                if (node.status == args.expect and no_motion_at_end and final_valid and
                        bool(node.path_size) == expects_motion and
                        node.moving_before_terminal == expects_motion):
                    validated = True
                    break
        finally:
            report = node.report(validated)
            (args.output / "result.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
            print(json.dumps(report))
            node.destroy_node()
            rclpy.try_shutdown()
    raise SystemExit(0 if validated else 1)


if __name__ == "__main__":
    main()
