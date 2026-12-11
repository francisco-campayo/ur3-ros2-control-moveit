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


def build_moveit_config(tool, sim_gazebo=False, grasp_targets=()):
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
        "grasp_targets": ",".join(grasp_targets),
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


def _scene_params(scene):
    import yaml

    with open(scene_file(scene), encoding="utf-8") as f:
        return yaml.safe_load(f)["scene_loader"]["ros__parameters"]


def scene_obstacles(scene):
    """Lista de (nombre, datos) de los obstáculos fijos de la escena."""
    params = _scene_params(scene)
    return [(name, params[name]) for name in params.get("obstacles", [])]


def scene_parts(scene):
    """Lista de (nombre, datos) de las piezas manipulables de la escena."""
    params = _scene_params(scene)
    return [(name, params[name]) for name in params.get("parts", [])]


def gazebo_spawn_pose_args(obj):
    """Argumentos de pose para 'ros_gz_sim create'.

    create IGNORA el <pose> del SDF y coloca el modelo con sus propios
    argumentos -x -y -z -R -P -Y (por defecto 0): hay que pasarlos siempre.
    """
    x, y, z = obj["position"]
    roll, pitch, yaw = obj.get("rpy", [0.0, 0.0, 0.0])
    return ["-x", str(x), "-y", str(y), "-z", str(z),
            "-R", str(roll), "-P", str(pitch), "-Y", str(yaw)]


def _inertia_xml(obj):
    """Inercia de un sólido homogéneo (caja o cilindro) con la masa del YAML."""
    m = float(obj["mass"])
    if obj["shape"] == "box":
        x, y, z = obj["dimensions"]
        ixx, iyy, izz = m * (y**2 + z**2) / 12, m * (x**2 + z**2) / 12, m * (x**2 + y**2) / 12
    else:
        h, r = obj["dimensions"]
        ixx = iyy = m * (3 * r**2 + h**2) / 12
        izz = m * r**2 / 2
    return (f"<inertial><mass>{m}</mass><inertia><ixx>{ixx}</ixx><iyy>{iyy}</iyy>"
            f"<izz>{izz}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>")


def gazebo_sdf(name, obj, static=True):
    """Modelo SDF equivalente al objeto de la escena (para Gazebo).

    static=True para obstáculos; las piezas son dinámicas (static=False) y
    llevan masa e inercia. El link se llama 'link': es el child_link del
    DetachableJoint de la ventosa. Sin <pose>: la posición se da al crearlo
    (gazebo_spawn_pose_args).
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
    <static>{"true" if static else "false"}</static>
    <link name="link">{"" if static else _inertia_xml(obj)}
      <collision name="collision"><geometry>{geometry}</geometry></collision>
      <visual name="visual">
        <geometry>{geometry}</geometry>
        <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>"""
