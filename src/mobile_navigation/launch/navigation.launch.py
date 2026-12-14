"""Gazebo, bridge, robot description, estimator, navigation, and watchdog."""
from pathlib import Path
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.actions import Shutdown
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro

from nav_experiments.scenarios import load
from nav_experiments.world import sdf


def launch_nodes(context):
    share = Path(get_package_share_directory("mobile_navigation"))

    def arg(name):
        return LaunchConfiguration(name).perform(context)

    matrix = load(Path(arg("matrix"))) if arg("matrix") else load(share / "config/matrix.json")
    layout = matrix["layouts"][arg("layout")]
    profile = matrix["profiles"][arg("profile")]
    start, goal = layout["start"], layout["goal"]
    if arg("trial"):
        trial = matrix["navigation_trials"][int(arg("trial"))]
        layout = matrix["layouts"][trial["layout"]]
        profile = matrix["profiles"][trial["profile"]]
        start, goal = trial["start"], trial["goal"]
    seed = int(arg("seed"))
    if not 0 <= seed < 2**32:
        raise ValueError("seed must be an unsigned 32-bit integer")
    rates = {key: arg(key) for key in ("wheel_hz", "imu_hz", "scan_hz", "camera_hz")}
    if not all(1 <= float(rate) <= 200 for rate in rates.values()):
        raise ValueError("sensor rates must be in [1, 200] Hz")
    description = xacro.process_file(str(share / "description/robot.urdf.xacro"),
                                     mappings=rates).toxml()
    scratch = TemporaryDirectory(prefix="mobile_navigation_")
    directory = Path(scratch.name)
    world, robot = directory / "navigation.sdf", directory / "robot.urdf"
    world.write_text(sdf(matrix["bounds"], layout["obstacles"], layout.get("hazard")), encoding="utf-8")
    robot.write_text(description, encoding="utf-8")

    def cleanup(_context):
        scratch.cleanup()
        return []

    gazebo = ["gz", "sim", "-r", "-v", "3"]
    if arg("headless") == "true":
        gazebo.extend(["-s", "--headless-rendering"])
    config = str(share / "config/navigation.yaml")
    clock = {"use_sim_time": True}
    rectangles = [v for rect in layout["obstacles"] for v in rect]
    nav = {"bounds": matrix["bounds"], "resolution": matrix["resolution"], "goal": goal,
           "auto_goal": arg("auto_goal") == "true"}
    if rectangles:
        nav["rectangles"] = rectangles

    server = ExecuteProcess(cmd=[*gazebo, str(world)], output="screen")
    spawn = Node(package="ros_gz_sim", executable="create", output="screen",
                 arguments=["-world", "navigation", "-name", "navigation_robot", "-file", str(robot),
                            "-x", str(start[0]), "-y", str(start[1]), "-z", "0.082", "-Y", str(start[2])])

    def check_spawn(event, _context):
        return [Shutdown(reason=f"Robot creation exited with code {event.returncode}")] if event.returncode else []

    actions = [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        RegisterEventHandler(OnProcessExit(target_action=server,
                                          on_exit=[Shutdown(reason="Gazebo exited")])),
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=check_spawn)),
        server, spawn,
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             parameters=[{"config_file": str(share / "config/bridge.yaml")}]),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[clock, {"robot_description": ParameterValue(description, value_type=str)}]),
        Node(package="mobile_navigation", executable="estimator", output="screen",
             parameters=[config, clock, {"start_x": start[0], "start_y": start[1],
                                         "start_yaw": start[2], "seed": seed, **profile}]),
        Node(package="mobile_navigation", executable="navigator", output="screen",
             parameters=[config, clock, nav]),
        Node(package="mobile_navigation", executable="watchdog", output="screen",
             parameters=[config, clock]),
    ]
    if arg("rviz") == "true":
        actions.append(Node(package="rviz2", executable="rviz2", output="screen", parameters=[clock],
                            arguments=["-d", str(share / "config/navigation.rviz")]))
    return actions


def generate_launch_description():
    defaults = {
        "layout": "open", "profile": "clean", "trial": "", "matrix": "", "seed": "11",
        "headless": "true", "rviz": "false", "auto_goal": "true",
        "wheel_hz": "50", "imu_hz": "100", "scan_hz": "20", "camera_hz": "10",
    }
    return LaunchDescription([*(DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()),
                              OpaqueFunction(function=launch_nodes)])
