"""Arranque completo del UR3 en simulación: Gazebo + ros2_control + MoveIt + RViz.

Reemplaza a 'ur_simulation_gz ur_sim_moveit.launch.py', que fuerza
launch_rviz=true y abre un RViz que, con las versiones actuales de los
paquetes de UR, no carga el modelo (parámetros de joint_limits con tipos
inconsistentes). Aquí se reutilizan los launch oficiales sin modificarlos y
se sustituye solo RViz por rviz_moveit.launch.py.

Uso:
    ros2 launch ur_moveit_cpp ur3_sim_moveit.launch.py
    ros2 launch ur_moveit_cpp ur3_sim_moveit.launch.py use_rviz:=false

Nota de diseño: los launch_arguments de un IncludeLaunchDescription se
filtran al launch padre. Por eso nuestro argumento se llama 'use_rviz' y no
'launch_rviz': el launch_rviz:=false que pasamos a los launch de UR no puede
pisarlo. No se usa GroupAction(scoped=True) porque los launch de UR registran
manejadores de eventos (OnProcessExit) que se ejecutan después de cerrar el
ámbito y dejan de encontrar sus argumentos.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_rviz = LaunchConfiguration("use_rviz")
    gazebo_gui = LaunchConfiguration("gazebo_gui")

    # 1. Gazebo + ros2_control (launch oficial de UR, sin su RViz)
    sim_control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("ur_simulation_gz"), "launch", "ur_sim_control.launch.py"])),
        launch_arguments={
            "ur_type": "ur3",
            "launch_rviz": "false",
            "gazebo_gui": gazebo_gui,
        }.items(),
    )

    # 2. move_group (launch oficial de UR, sin su RViz)
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("ur_moveit_config"), "launch", "ur_moveit.launch.py"])),
        launch_arguments={
            "ur_type": "ur3",
            "use_sim_time": "true",
            "launch_rviz": "false",
        }.items(),
    )

    # 3. RViz propio con los parámetros de MoveIt cargados correctamente
    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("ur_moveit_cpp"), "launch", "rviz_moveit.launch.py"])),
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument("use_rviz", default_value="true",
                              description="Abrir RViz con MoveIt"),
        DeclareLaunchArgument("gazebo_gui", default_value="true",
                              description="Abrir la interfaz gráfica de Gazebo"),
        sim_control,
        moveit,
        rviz,
    ])
