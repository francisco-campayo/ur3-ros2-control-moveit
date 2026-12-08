"""RViz con el plugin de MoveIt para la celda del UR3.

Lo incluye ur3_sim_moveit.launch.py; también se puede lanzar suelto:
    ros2 launch ur_moveit_cpp rviz_moveit.launch.py tool:=epick

Los parámetros se cargan con MoveItConfigsBuilder: el RViz de
ur_moveit_config recibe los límites de robot_description_planning con tipos
inconsistentes (double/string) y no carga el modelo.
"""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from ur3_cell_config import DEFAULT_TOOL, build_moveit_config  # noqa: E402


def launch_setup(context):
    tool = LaunchConfiguration("tool").perform(context)
    moveit_config = build_moveit_config(tool)
    rviz_config = os.path.join(
        get_package_share_directory("ur_moveit_config"), "config", "moveit.rviz")

    return [Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_moveit",
        output="log",
        arguments=["-d", rviz_config],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
            {"use_sim_time": True},
        ],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("tool", default_value=DEFAULT_TOOL,
                              description="Herramienta montada: none | epick"),
        SetEnvironmentVariable("LC_NUMERIC", "C"),
        OpaqueFunction(function=launch_setup),
    ])
