#!/usr/bin/env python3
"""Check expanded Xacro, SDF geometry, and declared bridge interfaces."""
from pathlib import Path
from xml.etree import ElementTree as ET

import xacro
import yaml

from benchmark import PACKAGE
from nav_experiments.scenarios import load
from nav_experiments.world import sdf


def check():
    matrix = load(PACKAGE / "config/matrix.json")
    robot = ET.fromstring(xacro.process_file(str(PACKAGE / "description/robot.urdf.xacro"),
                                           mappings={"scan_hz": "17", "wheel_hz": "45"}).toxml())
    links = {link.get("name") for link in robot.findall("link")}
    joints = {joint.get("name") for joint in robot.findall("joint")}
    assert {"base_link", "imu_link", "laser_link", "camera_optical_frame",
            "left_wheel", "right_wheel", "caster_link", "front_support_link"} <= links
    assert {"left_wheel_joint", "right_wheel_joint"} <= joints
    for joint in robot.findall("joint"):
        assert joint.find("parent").get("link") in links
        assert joint.find("child").get("link") in links
    sensors = {sensor.findtext("topic"): sensor for sensor in robot.findall("./gazebo/sensor")}
    assert sensors["/robot/scan"].findtext("update_rate") == "17"
    actuators = {element.get("name").rsplit("::", 1)[1]: element
                 for element in robot.findall("./gazebo/plugin")}
    drive = actuators["DiffDrive"]
    assert drive.findtext("odom_publish_frequency") == "45"
    assert float(drive.findtext("wheel_separation")) == .34
    assert float(drive.findtext("wheel_radius")) == .08
    bridges = yaml.safe_load((PACKAGE / "config/bridge.yaml").read_text(encoding="utf-8"))
    topics = {entry["gz_topic_name"]: entry for entry in bridges}
    assert topics["/clock"]["qos_profile"] == "CLOCK"
    assert topics[drive.findtext("topic")]["direction"] == "ROS_TO_GZ"
    assert topics[drive.findtext("odom_topic")]["ros_topic_name"] == "/sim/wheel"
    assert topics[actuators["OdometryPublisher"].findtext("odom_topic")]["ros_topic_name"] == (
        "/evaluation/ground_truth")
    assert topics[actuators["JointStatePublisher"].findtext("topic")]["ros_type_name"] == (
        "sensor_msgs/msg/JointState")
    assert {"imu_link", "laser_link", "camera_optical_frame"} <= {
        topics[name]["frame_id"] for name in sensors
    }
    for name, layout in matrix["layouts"].items():
        world = ET.fromstring(sdf(matrix["bounds"], layout["obstacles"], layout.get("hazard")))
        assert world.find("world").get("name") == "navigation"
        assert len(world.findall("world/plugin")) == 5
        models = {model.get("name"): model for model in world.findall("world/model")}
        assert len(models) == 5 + len(layout["obstacles"]) + ("hazard" in layout)
        for index, rect in enumerate(layout["obstacles"], start=4):
            box = models[f"wall_{index}"]
            sx, sy, _ = map(float, box.findtext(".//collision/geometry/box/size").split())
            assert abs(sx - (rect[2]-rect[0])) < 1e-10, name
            assert abs(sy - (rect[3]-rect[1])) < 1e-10, name
    print(f"Expanded robot and checked bridge contract plus {len(matrix['layouts'])} generated worlds")


if __name__ == "__main__":
    check()
