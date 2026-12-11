"""Arranque completo de la celda del UR3: Gazebo + ros2_control + MoveIt + RViz.

Uso:
    ros2 launch ur_moveit_cpp ur3_sim_moveit.launch.py                 # con EPick
    ros2 launch ur_moveit_cpp ur3_sim_moveit.launch.py tool:=none      # sin herramienta
    ros2 launch ur_moveit_cpp ur3_sim_moveit.launch.py scene:=wall     # escena: none | wall | pillar
    ros2 launch ur_moveit_cpp ur3_sim_moveit.launch.py use_rviz:=false gazebo_gui:=false

Todos los nodos (Gazebo, robot_state_publisher, move_group y RViz) usan el
mismo URDF/SRDF de ur3_cell_description, generado con la herramienta elegida.
La escena (obstáculos) se carga en Gazebo (modelos estáticos) y en MoveIt
(nodo scene_loader) desde el mismo YAML de ur3_cell_description/scenes/.
Los nodos replican los de ur_simulation_gz/ur_sim_control.launch.py y
ur_moveit_config/ur_moveit.launch.py, pero con nuestra descripción del robot.
"""

import os
import sys

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from ur3_cell_config import (DEFAULT_SCENE, DEFAULT_TOOL, build_moveit_config,  # noqa: E402
                             gazebo_sdf, gazebo_spawn_pose_args, scene_file,
                             scene_obstacles, scene_parts)


def launch_setup(context):
    tool = LaunchConfiguration("tool").perform(context)
    scene = LaunchConfiguration("scene").perform(context)
    gazebo_gui = LaunchConfiguration("gazebo_gui").perform(context) == "true"

    parts = scene_parts(scene)
    part_names = [name for name, _ in parts]
    moveit_config = build_moveit_config(tool, sim_gazebo=True, grasp_targets=part_names)
    sim_time = {"use_sim_time": True}

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[moveit_config.robot_description, sim_time],
    )

    gz_args = ("" if gazebo_gui else "-s ") + "-r -v 4 empty.sdf"
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])),
        launch_arguments={"gz_args": gz_args}.items(),
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=["-topic", "robot_description", "-name", "ur", "-allow_renaming", "true"],
    )

    # Puente ROS <-> Gazebo: reloj + topics de la ventosa de cada pieza
    bridge_topics = ["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"]
    for name in part_names:
        bridge_topics += [
            f"/vacuum/{name}/attach@std_msgs/msg/Empty]gz.msgs.Empty",
            f"/vacuum/{name}/detach@std_msgs/msg/Empty]gz.msgs.Empty",
            f"/vacuum/{name}/state@std_msgs/msg/String[gz.msgs.StringMsg",
        ]
    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=bridge_topics,
        output="screen",
    )

    joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "-c", "/controller_manager"],
    )
    trajectory_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["scaled_joint_trajectory_controller", "-c", "/controller_manager"],
    )

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            sim_time,
            {"publish_robot_description_semantic": True},
            # Resolución de la comprobación de colisiones de OMPL entre estados,
            # como fracción de la extensión del espacio articular. Con los
            # límites de +-2*pi del UR esa extensión es enorme y el valor por
            # defecto (0.005) equivale a ~0.14 rad entre comprobaciones: unos
            # 5 cm en la punta, más que el grosor del muro (4 cm). OMPL
            # "atravesaba" el muro y ValidateSolution rechazaba el camino.
            {"ompl.ur_manipulator.longest_valid_segment_fraction": 0.0005},
        ],
    )

    # Escena: obstáculos (estáticos) y piezas (dinámicas) en Gazebo +
    # objetos de colisión en MoveIt
    spawn_scene = [
        Node(
            package="ros_gz_sim",
            executable="create",
            output="screen",
            arguments=["-string", gazebo_sdf(name, obj, static=is_obstacle), "-name", name,
                       *gazebo_spawn_pose_args(obj)],
        )
        for is_obstacle, objects in ((True, scene_obstacles(scene)), (False, parts))
        for name, obj in objects
    ]
    scene_loader = Node(
        package="ur_moveit_cpp",
        executable="scene_loader",
        output="screen",
        parameters=[scene_file(scene), sim_time],
    )

    # Ventosa simulada (solo si la herramienta puede coger piezas)
    vacuum_gripper = Node(
        package="ur_moveit_cpp",
        executable="vacuum_gripper",
        output="screen",
        parameters=[{"parts": part_names}, sim_time],
        condition=IfCondition("true" if (tool == "epick" and part_names) else "false"),
    )

    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("ur_moveit_cpp"), "launch", "rviz_moveit.launch.py"])),
        launch_arguments={"tool": tool}.items(),
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )

    return [
        robot_state_publisher,
        gazebo,
        spawn_robot,
        clock_bridge,
        joint_state_broadcaster,
        trajectory_controller,
        move_group,
        *spawn_scene,
        scene_loader,
        vacuum_gripper,
        rviz,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("tool", default_value=DEFAULT_TOOL,
                              description="Herramienta montada: none | epick"),
        DeclareLaunchArgument("scene", default_value=DEFAULT_SCENE,
                              description="Escena de obstáculos: none | wall | pillar"),
        DeclareLaunchArgument("use_rviz", default_value="true",
                              description="Abrir RViz con MoveIt"),
        DeclareLaunchArgument("gazebo_gui", default_value="true",
                              description="Abrir la interfaz gráfica de Gazebo"),
        SetEnvironmentVariable("LC_NUMERIC", "C"),
        OpaqueFunction(function=launch_setup),
    ])
