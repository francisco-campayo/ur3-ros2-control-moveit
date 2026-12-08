"""Configuración de MoveIt común a los launch de la celda del UR3.

No es un launch: lo importan ur3_sim_moveit, rviz_moveit y run_move_arm.
"""

import os

from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder

# Herramienta por defecto de la simulación (ur3_sim_moveit.launch.py).
DEFAULT_TOOL = "epick"


def controllers_file():
    return os.path.join(
        get_package_share_directory("ur_simulation_gz"), "config", "ur_controllers.yaml")


def build_moveit_config(tool, sim_gazebo=False):
    """MoveItConfigs con el URDF/SRDF de ur3_cell_description.

    Los YAML de MoveIt (kinematics, joint_limits, OMPL, controladores) se
    siguen tomando de ur_moveit_config, sin modificar.
    """
    cell = get_package_share_directory("ur3_cell_description")
    urdf_mappings = {
        "ur_type": "ur3",
        "tool": tool,
        "sim_gazebo": "true" if sim_gazebo else "false",
        "simulation_controllers": controllers_file(),
    }
    return (
        MoveItConfigsBuilder("ur", package_name="ur_moveit_config")
        .robot_description(
            file_path=os.path.join(cell, "urdf", "ur3_cell.urdf.xacro"),
            mappings=urdf_mappings)
        .robot_description_semantic(
            file_path=os.path.join(cell, "srdf", "ur3_cell.srdf.xacro"),
            mappings={"tool": tool})
        .to_moveit_configs()
    )


def client_node_parameters():
    """Parámetros para nodos propios que usan MoveGroupInterface.

    NO incluyen robot_description ni robot_description_semantic: el nodo los
    pide a move_group al arrancar (ur_moveit_cpp/robot_model_utils.hpp), así
    que siempre usa la herramienta con la que se lanzó la simulación. Lo que
    se pasa aquí no depende de la herramienta.
    """
    config = build_moveit_config(DEFAULT_TOOL)
    return [
        config.robot_description_kinematics,
        config.joint_limits,
        {"use_sim_time": True},
    ]
