"""Configuración de MoveIt común a todos los launch de la celda del UR3.

No es un launch: lo importan ur3_sim_moveit, rviz_moveit y run_move_arm para
que los tres usen exactamente el mismo URDF/SRDF (misma herramienta).
"""

import os

from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder

# Herramienta por defecto de TODOS los launch. Si se cambia en uno con
# tool:=..., hay que pasar el mismo valor al resto.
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
