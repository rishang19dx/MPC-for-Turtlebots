"""Laptop side of a real-robot run: obstacle extractor + tracking controller (+ RViz).

Defaults are the TurtleBot 4 "robot1" (namespaced /robot1/odom, /robot1/scan, /robot1/tf).
TurtleBot3 Burger:  ros2 launch tb3_mpc real.launch.py robot_model:=burger namespace:=

The controller publishes to /<namespace>/cmd_vel_safe (/cmd_vel_safe without one); the relay on the
robot forwards it to the robot's cmd_vel with a timeout. Start the robot side FIRST.
Second TurtleBot 4:  ros2 launch tb3_mpc real.launch.py namespace:=robot2

  ros2 launch tb3_mpc real.launch.py controller:=nmpc reference:='{"type": "figure8", "a": 0.8}'
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    lc = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    pkg = get_package_share_directory("tb3_mpc")
    params_file = os.path.join(pkg, "config", "tb3_mpc.yaml")
    offset = [float(v) for v in lc("ref_offset").split(",")]
    use_obstacles = lc("use_obstacles").lower() == "true"
    robot = lc("robot_model")
    ns = lc("namespace").strip("/")
    # robot-side topics live under the namespace; /obstacles and /estop stay global
    remap = [(f"/{t}", f"/{ns}/{t}") for t in ("scan", "odom", "tf", "tf_static")] if ns else []
    # forward-sector proximity stop is measured from the LiDAR: larger body -> larger distance
    prox = {"burger": 0.13, "tb4": 0.25}.get(robot, 0.13)
    base = {"burger": "base_footprint", "tb4": "base_link"}.get(robot, "base_footprint")
    # TurtleBot 4: the LiDAR plate's standoff posts appear in the scan a few cm out
    self_filter = {"burger": 0.0, "tb4": 0.20}.get(robot, 0.0)
    return [
        Node(package="tb3_mpc", executable="obstacle_extractor", output="screen",
             parameters=[params_file, {"robot_model": robot, "robot_frame": base,
                                       "self_filter_range": self_filter}], remappings=remap,
             condition=IfCondition(lc("use_obstacles"))),
        Node(package="tb3_mpc", executable="tracking_controller", output="screen",
             parameters=[params_file, {
                 "controller": lc("controller"), "safety_filter": lc("safety_filter").lower() == "true",
                 "reference": lc("reference"), "ref_offset": offset,
                 "use_obstacles": use_obstacles, "cmd_vel_topic": f"/{ns}/cmd_vel_safe" if ns else "/cmd_vel_safe",   # per robot: two TB4s never cross
                 "delay_compensation": float(lc("delay_compensation")),
                 "run_name": lc("run_name"), "notes": lc("notes"), "log_dir": os.path.expanduser(lc("log_dir")),
                 "start_delay": 3.0, "robot_model": robot, "proximity_stop_distance": prox,
                 "robot_frame": base, "self_filter_range": self_filter,
             }], remappings=remap),
        # robot_description too, so RViz draws the robot (TB4 meshes: ros-humble-turtlebot4-description)
        Node(package="rviz2", executable="rviz2", arguments=["-d", os.path.join(pkg, "rviz", "tb3_mpc.rviz")],
             remappings=remap + ([("/robot_description", f"/{ns}/robot_description")] if ns else []),
             condition=IfCondition(lc("rviz"))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("controller", default_value="nmpc"),
        DeclareLaunchArgument("robot_model", default_value="tb4", description="tb4 | burger"),
        DeclareLaunchArgument("namespace", default_value="robot1", description="robot topic namespace ('' for none)"),
        DeclareLaunchArgument("safety_filter", default_value="false"),
        DeclareLaunchArgument("reference", default_value='{"type": "figure8", "a": 0.8}'),
        DeclareLaunchArgument("ref_offset", default_value="0.0,0.0,0.0"),
        DeclareLaunchArgument("use_obstacles", default_value="true"),
        DeclareLaunchArgument("delay_compensation", default_value="0.15",
                              description="s; set from the measured step-response dead time"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("run_name", default_value=""),
        DeclareLaunchArgument("notes", default_value="", description="free text saved with the run log"),
        DeclareLaunchArgument("log_dir", default_value="~/tb3_mpc_logs/real"),
        OpaqueFunction(function=launch_setup),
    ])
