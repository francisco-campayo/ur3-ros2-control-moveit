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


# ---------------------------------------------------------------------------
# Escenas (obstáculos): ur3_cell_description/scenes/<scene>.yaml
# ---------------------------------------------------------------------------

DEFAULT_SCENE = "none"


def scene_file(scene):
    """Ruta del YAML de la escena. Falla con la lista de escenas si no existe."""
    scenes_dir = os.path.join(get_package_share_directory("ur3_cell_description"), "scenes")
    path = os.path.join(scenes_dir, scene + ".yaml")
    if not os.path.isfile(path):
        available = sorted(f[:-5] for f in os.listdir(scenes_dir) if f.endswith(".yaml"))
        raise RuntimeError(
            f"Escena desconocida '{scene}'. Disponibles: {', '.join(available)}")
    return path


def scene_objects(scene):
    """Lista de (nombre, datos) de los objetos de la escena."""
    import yaml

    with open(scene_file(scene), encoding="utf-8") as f:
        params = yaml.safe_load(f)["scene_loader"]["ros__parameters"]
    return [(name, params[name]) for name in params.get("objects", [])]


def gazebo_spawn_pose_args(obj):
    """Argumentos de pose para 'ros_gz_sim create'.

    create IGNORA el <pose> del SDF y coloca el modelo con sus propios
    argumentos -x -y -z -R -P -Y (por defecto 0): hay que pasarlos siempre.
    """
    x, y, z = obj["position"]
    roll, pitch, yaw = obj.get("rpy", [0.0, 0.0, 0.0])
    return ["-x", str(x), "-y", str(y), "-z", str(z),
            "-R", str(roll), "-P", str(pitch), "-Y", str(yaw)]


def gazebo_sdf(name, obj):
    """Modelo SDF estático equivalente al objeto de la escena (para Gazebo).

    Sin <pose>: la posición se da al crearlo (gazebo_spawn_pose_args).
    """
    if obj["shape"] == "box":
        geometry = "<box><size>{} {} {}</size></box>".format(*obj["dimensions"])
    elif obj["shape"] == "cylinder":
        height, radius = obj["dimensions"]
        geometry = f"<cylinder><radius>{radius}</radius><length>{height}</length></cylinder>"
    else:
        raise RuntimeError(f"Forma desconocida '{obj['shape']}' en '{name}'")

    color = " ".join(str(v) for v in obj.get("color", [0.5, 0.5, 0.5, 1.0]))
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <collision name="collision"><geometry>{geometry}</geometry></collision>
      <visual name="visual">
        <geometry>{geometry}</geometry>
        <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>"""
