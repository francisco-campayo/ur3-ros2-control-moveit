"""Nodo de la Fase 2: planificación rodeando un pilar.

Uso (con la simulación ya lanzada):
    ros2 launch ur_moveit_cpp run_move_arm.launch.py

No tiene argumento 'tool': el nodo obtiene el modelo del robot (y por tanto la
herramienta montada) de move_group al arrancar.
"""

import os
import sys

from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from ur3_cell_config import client_node_parameters  # noqa: E402


def generate_launch_description():
    move_arm = Node(
        package="ur_moveit_cpp",
        executable="move_arm",
        output="screen",
        parameters=client_node_parameters(),
    )

    return LaunchDescription([
        # Punto como separador decimal (el locale es_ES usa coma y rompe el parseo)
        SetEnvironmentVariable("LC_NUMERIC", "C"),
        move_arm,
    ])
