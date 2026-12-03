"""RViz con el plugin de MoveIt, con los parámetros cargados de forma limpia.

Sustituye al RViz que lanza ur_sim_moveit.launch.py: en las versiones actuales
de los paquetes de UR ese RViz recibe 'robot_description_planning.*' con tipos
inconsistentes (double/string) y no llega a cargar el modelo.

Uso:
    ros2 launch ur_simulation_gz ur_sim_moveit.launch.py ur_type:=ur3 launch_rviz:=false
    ros2 launch ur_moveit_cpp rviz_moveit.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    urdf_path = os.path.join(
        get_package_share_directory("ur_description"), "urdf", "ur.urdf.xacro")
    moveit_share = get_package_share_directory("ur_moveit_config")
    srdf_path = os.path.join(moveit_share, "srdf", "ur.srdf.xacro")
    rviz_config = os.path.join(moveit_share, "config", "moveit.rviz")

    mappings = {"name": "ur", "ur_type": "ur3"}
    moveit_config = (
        MoveItConfigsBuilder("ur", package_name="ur_moveit_config")
        .robot_description(file_path=urdf_path, mappings=mappings)
        .robot_description_semantic(file_path=srdf_path, mappings=mappings)
        .to_moveit_configs()
    )

    rviz_node = Node(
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
    )

    return LaunchDescription([
        SetEnvironmentVariable("LC_NUMERIC", "C"),
        rviz_node,
    ])
