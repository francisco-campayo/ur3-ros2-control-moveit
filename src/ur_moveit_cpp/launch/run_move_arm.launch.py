"""Nodo de la Fase 2: planificación rodeando un pilar.

Uso (con la simulación ya lanzada con la MISMA herramienta):
    ros2 launch ur_moveit_cpp run_move_arm.launch.py
    ros2 launch ur_moveit_cpp run_move_arm.launch.py tool:=none
"""

import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from ur3_cell_config import DEFAULT_TOOL, build_moveit_config  # noqa: E402


def launch_setup(context):
    tool = LaunchConfiguration("tool").perform(context)
    moveit_config = build_moveit_config(tool)

    return [Node(
        package="ur_moveit_cpp",
        executable="move_arm",
        output="screen",
        parameters=[moveit_config.to_dict(), {"use_sim_time": True}],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("tool", default_value=DEFAULT_TOOL,
                              description="Herramienta montada: none | epick"),
        # Punto como separador decimal (el locale es_ES usa coma y rompe el parseo)
        SetEnvironmentVariable("LC_NUMERIC", "C"),
        OpaqueFunction(function=launch_setup),
    ])
