"""Cinemática del TCP para el análisis (Fase 3A.3).

TCP = FK de my_ur_control (base_link -> tool0)  ∘  tool0 -> tcp (de /tf_static).

- La FK es la de tu ``ur_kinematics.py`` (misma calibración del fabricante,
  ``default_kinematics.yaml``). Aquí solo se vectoriza para evaluar decenas de
  miles de muestras de golpe; un test comprueba que da lo mismo que la original.
- La transformación tool0 -> tcp se lee del propio bag (/tf_static), así el
  análisis vale para cualquier herramienta (con tool:=none sale la identidad).

Sin dependencias de ROS: los mensajes de TF llegan ya convertidos a
(padre, hijo, matriz 4x4) desde bag_reader.
"""

from __future__ import annotations

import math
from collections import deque
from typing import Iterable, Sequence

import numpy as np

from my_ur_control.ur_kinematics import Pose, URKinematicsModel, find_kinematics_file

# Orden canónico de las articulaciones (el de ur_kinematics y el grupo de MoveIt)
UR_JOINTS = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)


def joint_order(names: Sequence[str]) -> list[int]:
    """Índices que reordenan ``names`` al orden canónico UR_JOINTS.

    Acepta prefijos (tf_prefix): 'ur_shoulder_pan_joint' -> shoulder_pan_joint.
    /joint_states de Gazebo no tiene por qué venir en el mismo orden que la
    trayectoria de MoveIt, por eso siempre se reordena por nombre.
    """
    idx = []
    for joint in UR_JOINTS:
        matches = [i for i, n in enumerate(names) if n == joint or n.endswith("_" + joint)
                   or n.endswith("/" + joint)]
        if len(matches) != 1:
            raise ValueError(f"No encuentro una única articulación '{joint}' en {list(names)}")
        idx.append(matches[0])
    return idx


# ---------------------------------------------------------------------------
# Transformaciones
# ---------------------------------------------------------------------------

def quat_to_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    """Cuaternión (x, y, z, w) -> matriz de rotación 3x3."""
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def make_transform(translation: Sequence[float], quaternion_xyzw: Sequence[float]) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = quat_to_matrix(*quaternion_xyzw)
    T[:3, 3] = translation
    return T


def invert_transform(T: np.ndarray) -> np.ndarray:
    Ti = np.eye(4)
    R = T[:3, :3]
    Ti[:3, :3] = R.T
    Ti[:3, 3] = -R.T @ T[:3, 3]
    return Ti


def lookup_transform(edges: Iterable[tuple[str, str, np.ndarray]], parent: str, child: str) -> np.ndarray:
    """Transformación parent -> child componiendo aristas (padre, hijo, T_padre_hijo).

    Recorre el árbol de TF en ambos sentidos (invierte las aristas recorridas al
    revés), como hace tf2. Lanza KeyError si no hay camino.
    """
    graph: dict[str, list[tuple[str, np.ndarray]]] = {}
    for p, c, T in edges:
        graph.setdefault(p, []).append((c, T))
        graph.setdefault(c, []).append((p, invert_transform(T)))
    if parent == child:
        return np.eye(4)
    if parent not in graph or child not in graph:
        raise KeyError(f"No hay TF entre '{parent}' y '{child}'")
    queue = deque([(parent, np.eye(4))])
    seen = {parent}
    while queue:
        frame, T = queue.popleft()
        for nxt, T_step in graph.get(frame, []):
            if nxt in seen:
                continue
            T_nxt = T @ T_step
            if nxt == child:
                return T_nxt
            seen.add(nxt)
            queue.append((nxt, T_nxt))
    raise KeyError(f"No hay TF entre '{parent}' y '{child}'")


# ---------------------------------------------------------------------------
# FK vectorizada
# ---------------------------------------------------------------------------

def _rz_batch(angles: np.ndarray) -> np.ndarray:
    c, s = np.cos(angles), np.sin(angles)
    T = np.zeros((len(angles), 4, 4))
    T[:, 0, 0] = c
    T[:, 0, 1] = -s
    T[:, 1, 0] = s
    T[:, 1, 1] = c
    T[:, 2, 2] = 1.0
    T[:, 3, 3] = 1.0
    return T


class TcpKinematics:
    """FK del TCP en el marco ``base_frame`` (por defecto world) a partir de q (N, 6)."""

    def __init__(self, model: URKinematicsModel, T_tool0_tcp: np.ndarray | None = None,
                 T_base_robot: np.ndarray | None = None):
        self.model = model
        self.T_tool0_tcp = np.eye(4) if T_tool0_tcp is None else np.asarray(T_tool0_tcp)
        # world -> base_link (identidad si el robot está en el origen)
        self.T_base_robot = np.eye(4) if T_base_robot is None else np.asarray(T_base_robot)

        # Mismas constantes que URKinematicsModel.forward_kinematics
        head = np.eye(4)
        head[:3, :3] = np.array([[-1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0]])  # Rz(pi)
        self._head = head
        self._origins = [o.as_matrix() for o in model.joint_origins]
        self._flange_tool0 = (
            Pose(0, 0, 0, 0.0, -math.pi / 2.0, -math.pi / 2.0).as_matrix()
            @ Pose(0, 0, 0, math.pi / 2.0, 0.0, math.pi / 2.0).as_matrix()
        )

    @classmethod
    def from_default_file(cls, ur_type: str = "ur3", **kwargs) -> "TcpKinematics":
        return cls(URKinematicsModel.from_yaml(find_kinematics_file(ur_type)), **kwargs)

    def tool0(self, q: np.ndarray) -> np.ndarray:
        """base_link -> tool0 para cada fila de q: (N, 4, 4)."""
        q = np.atleast_2d(np.asarray(q, dtype=float))
        T = np.broadcast_to(self._head, (len(q), 4, 4)).copy()
        for i in range(6):
            T = T @ self._origins[i] @ _rz_batch(q[:, i])
        return T @ self._flange_tool0

    def tcp(self, q: np.ndarray) -> np.ndarray:
        """base_frame -> tcp para cada fila de q: (N, 4, 4)."""
        return self.T_base_robot @ self.tool0(q) @ self.T_tool0_tcp

    def tcp_positions(self, q: np.ndarray) -> np.ndarray:
        return self.tcp(q)[:, :3, 3]
