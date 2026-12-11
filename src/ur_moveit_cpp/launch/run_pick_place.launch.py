"""Pick & place de la caja (Fase 3A).

Uso (con la simulación ya lanzada, con cualquier escena):
    ros2 launch ur_moveit_cpp run_pick_place.launch.py              # 1 ciclo
    ros2 launch ur_moveit_cpp run_pick_place.launch.py cycles:=4    # ida y vuelta x2
    ros2 launch ur_moveit_cpp run_pick_place.launch.py free_velocity:=0.8 linear_velocity:=0.2
    ros2 launch ur_moveit_cpp run_pick_place.launch.py transit_height:=0.30

Con cycles > 1 la caja va y vuelve entre las dos posiciones (A->B, B->A...).
El resto de parámetros (posiciones, alturas, reintentos...) tienen sus valores
por defecto en src/pick_place.cpp y se pueden sobrescribir con --ros-args.
"""

import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from ur3_cell_config import client_node_parameters  # noqa: E402


def generate_launch_description():
    pick_place = Node(
        package="ur_moveit_cpp",
        executable="pick_place",
        output="screen",
        parameters=client_node_parameters() + [{
            "cycles": ParameterValue(LaunchConfiguration("cycles"), value_type=int),
            "free_velocity": ParameterValue(LaunchConfiguration("free_velocity"), value_type=float),
            "linear_velocity": ParameterValue(LaunchConfiguration("linear_velocity"), value_type=float),
            "transit_height": ParameterValue(LaunchConfiguration("transit_height"), value_type=float),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument("cycles", default_value="1",
                              description="Número de pick & place (la caja va y vuelve)"),
        DeclareLaunchArgument("free_velocity", default_value="0.5",
                              description="Factor de velocidad en tramos libres (0-1]"),
        DeclareLaunchArgument("linear_velocity", default_value="0.1",
                              description="Factor de velocidad en tramos rectos (0-1]"),
        DeclareLaunchArgument("transit_height", default_value="0.25",
                              description="z del TCP (m) en los desplazamientos entre zonas"),
        SetEnvironmentVariable("LC_NUMERIC", "C"),
        pick_place,
    ])
