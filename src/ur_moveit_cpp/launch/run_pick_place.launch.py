"""Pick & place de la caja (Fase 3A).

Uso (con la simulación ya lanzada, con cualquier escena):
    ros2 launch ur_moveit_cpp run_pick_place.launch.py              # 1 ciclo
    ros2 launch ur_moveit_cpp run_pick_place.launch.py cycles:=4    # ida y vuelta x2
    ros2 launch ur_moveit_cpp run_pick_place.launch.py free_velocity:=0.8 linear_velocity:=0.2
    ros2 launch ur_moveit_cpp run_pick_place.launch.py transit_height:=0.30

Grabación para métricas (Fase 3A.3):
    ros2 launch ur_moveit_cpp run_pick_place.launch.py cycles:=3 record:=true tag:=wall
  -> experiments/<fecha>_<tag>/ (rosbag2, formato MCAP) en el directorio actual
     con /joint_states, /tf, /tf_static y /pick_place/events. La grabación se
     cierra sola cuando termina el pick & place.

Con cycles > 1 la caja va y vuelve entre las dos posiciones (A->B, B->A...).
El resto de parámetros (posiciones, alturas, reintentos...) tienen sus valores
por defecto en src/pick_place.cpp y se pueden sobrescribir con --ros-args.
"""

import os
import sys
from datetime import datetime

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from ur3_cell_config import client_node_parameters  # noqa: E402

RECORDED_TOPICS = ["/joint_states", "/tf", "/tf_static", "/pick_place/events"]


def launch_setup(context):
    record = LaunchConfiguration("record").perform(context).lower() == "true"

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
    if not record:
        return [pick_place]

    tag = LaunchConfiguration("tag").perform(context)
    out_dir = os.path.join(os.getcwd(), "experiments",
                           datetime.now().strftime("%Y%m%d_%H%M%S") + "_" + tag)
    os.makedirs(os.path.dirname(out_dir), exist_ok=True)
    print(f"[run_pick_place] Grabando en: {out_dir}")

    recorder = ExecuteProcess(
        cmd=["ros2", "bag", "record", "-s", "mcap", "-o", out_dir, *RECORDED_TOPICS],
        output="screen",
    )
    return [
        recorder,
        # Margen para que rosbag2 se suscriba antes del primer evento
        TimerAction(period=3.0, actions=[pick_place]),
        # Al terminar el pick & place (bien o mal) se cierra todo, también la grabación
        RegisterEventHandler(OnProcessExit(
            target_action=pick_place,
            on_exit=[EmitEvent(event=Shutdown(reason="pick_place terminado"))],
        )),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("cycles", default_value="1",
                              description="Número de pick & place (la caja va y vuelve)"),
        DeclareLaunchArgument("free_velocity", default_value="0.5",
                              description="Factor de velocidad en tramos libres (0-1]"),
        DeclareLaunchArgument("linear_velocity", default_value="0.1",
                              description="Factor de velocidad en tramos rectos (0-1]"),
        DeclareLaunchArgument("transit_height", default_value="0.25",
                              description="z del TCP (m) en los desplazamientos entre zonas"),
        DeclareLaunchArgument("record", default_value="false",
                              description="Grabar un rosbag2 para las métricas"),
        DeclareLaunchArgument("tag", default_value="run",
                              description="Etiqueta del experimento (nombre de la carpeta)"),
        SetEnvironmentVariable("LC_NUMERIC", "C"),
        OpaqueFunction(function=launch_setup),
    ])
