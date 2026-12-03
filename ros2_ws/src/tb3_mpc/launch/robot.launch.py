"""Robot (Raspberry Pi) side: optional TurtleBot3 bringup + cmd_vel safety relay.

Defaults are the TurtleBot 4 "robot1": its drivers start at boot, so this starts only the relay
(-> /robot1/cmd_vel). Without building the package, run the relay directly instead:
  python3 cmd_vel_relay.py --ros-args -p in_topic:=/robot1/cmd_vel_safe -p out_topic:=/robot1/cmd_vel

TurtleBot3 Burger (starts the driver too):
  ros2 launch tb3_mpc robot.launch.py bringup:=true out_topic:=/cmd_vel

Check the driver's cmd_vel type first:  ros2 topic info -v <cmd_vel topic>
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    lc = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    actions = []
    if lc("bringup").lower() == "true":
        # resolved only when needed: the TurtleBot 4 has no turtlebot3_bringup package
        from ament_index_python.packages import get_package_share_directory
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("turtlebot4_bringup"), "launch", "robot.launch.py"))))
    actions.append(Node(package="tb3_mpc", executable="cmd_vel_relay", output="screen",
                        parameters=[{"out_stamped": lc("out_stamped").lower() == "true",
                                     "timeout": float(lc("timeout")),
                                     "in_topic": lc("out_topic") + "_safe",   # what real.launch.py publishes
                                     "out_topic": lc("out_topic")}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("bringup", default_value="false", description="start turtlebot3_bringup (Burger only)"),
        DeclareLaunchArgument("out_stamped", default_value="false",
                              description="true if the robot's cmd_vel is TwistStamped"),
        DeclareLaunchArgument("out_topic", default_value="/robot1/cmd_vel", description="robot's velocity command topic"),
        DeclareLaunchArgument("timeout", default_value="0.3"),
        OpaqueFunction(function=launch_setup),
    ])
