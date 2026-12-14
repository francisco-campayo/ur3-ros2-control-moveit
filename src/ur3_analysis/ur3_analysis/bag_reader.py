"""Lectura del rosbag2 (MCAP) de un experimento -> estructuras con numpy.

Es la ÚNICA parte del paquete que depende de ROS (rosbag2_py y los mensajes).
El resto del análisis trabaja con las dataclasses de este módulo, así que se
puede probar con datos sintéticos sin simulador.

Tiempos: SIEMPRE la marca del mensaje (header.stamp / start / end), que está
en tiempo de SIMULACIÓN. La marca que pone rosbag2 al grabar es hora de pared
y, con Gazebo al ~38 % de tiempo real, inflaría todo ~2.6 veces.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .kinematics import joint_order, make_transform

TOPIC_JOINTS = "/joint_states"
TOPIC_TF = "/tf"
TOPIC_TF_STATIC = "/tf_static"
TOPIC_EVENTS = "/pick_place/events"


@dataclass
class JointSamples:
    """Muestras de /joint_states, ordenadas por tiempo y en el orden UR_JOINTS."""
    t: np.ndarray          # (N,) s, tiempo de simulación
    q: np.ndarray          # (N, 6) rad


@dataclass
class PlannedTrajectory:
    t: np.ndarray          # (M,) s, time_from_start
    q: np.ndarray          # (M, 6) rad, orden UR_JOINTS
    qd: np.ndarray | None = None   # (M, 6) rad/s, si la trayectoria trae velocidades

    @property
    def duration(self) -> float:
        return float(self.t[-1]) if len(self.t) else 0.0


@dataclass
class PhaseEventData:
    cycle: int
    phase: str
    kind: str              # free | linear | gripper | home
    planner: str
    start: float           # s, tiempo de simulación
    end: float
    planning_time: float   # s de cálculo (reloj de la CPU, no de simulación)
    attempts: int
    cartesian_fraction: float
    success: bool
    message: str
    planned: PlannedTrajectory | None


@dataclass
class TfMessage:
    """Un mensaje de /tf: todas sus transformaciones comparten la marca de tiempo."""
    stamp: float
    edges: list            # [(padre, hijo, T 4x4)]


@dataclass
class ExperimentData:
    name: str
    joints: JointSamples
    events: list[PhaseEventData]
    static_edges: list = field(default_factory=list)   # [(padre, hijo, T)]
    tf: list[TfMessage] = field(default_factory=list)


def _stamp(t) -> float:
    return t.sec + t.nanosec * 1e-9


def _tf_edges(msg) -> list:
    edges = []
    for tr in msg.transforms:
        tl, rot = tr.transform.translation, tr.transform.rotation
        edges.append((tr.header.frame_id.lstrip("/"), tr.child_frame_id.lstrip("/"),
                      make_transform((tl.x, tl.y, tl.z), (rot.x, rot.y, rot.z, rot.w))))
    return edges


def _planned(traj) -> PlannedTrajectory | None:
    if not traj.points:
        return None
    order = joint_order(list(traj.joint_names))
    t = np.array([p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in traj.points])
    q = np.array([[p.positions[i] for i in order] for p in traj.points])
    qd = None
    if all(len(p.velocities) == len(p.positions) for p in traj.points):
        qd = np.array([[p.velocities[i] for i in order] for p in traj.points])
    return PlannedTrajectory(t=t, q=q, qd=qd)


def read_experiment(bag_dir: str | Path) -> ExperimentData:
    """Lee un experimento grabado con run_pick_place.launch.py record:=true."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    bag_dir = Path(bag_dir).expanduser().resolve()
    if not (bag_dir / "metadata.yaml").is_file():
        raise FileNotFoundError(f"{bag_dir} no parece un rosbag2 (falta metadata.yaml)")

    reader = rosbag2_py.SequentialReader()
    # storage_id vacío: rosbag2 lo detecta (mcap) a partir de metadata.yaml
    reader.open(rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id=""),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    for needed in (TOPIC_JOINTS, TOPIC_EVENTS, TOPIC_TF_STATIC):
        if needed not in types:
            raise RuntimeError(f"El bag no tiene el topic {needed}")

    js_t, js_q, js_order = [], [], None
    events, static_edges, tf_msgs = [], [], []

    while reader.has_next():
        topic, data, _bag_time = reader.read_next()   # _bag_time: hora de pared, NO se usa
        if topic not in types:
            continue
        msg = deserialize_message(data, types[topic])

        if topic == TOPIC_JOINTS:
            if js_order is None:
                js_order = (list(msg.name), joint_order(list(msg.name)))
            elif list(msg.name) != js_order[0]:
                js_order = (list(msg.name), joint_order(list(msg.name)))
            js_t.append(_stamp(msg.header.stamp))
            js_q.append([msg.position[i] for i in js_order[1]])
        elif topic == TOPIC_EVENTS:
            events.append(PhaseEventData(
                cycle=msg.cycle, phase=msg.phase, kind=msg.kind, planner=msg.planner,
                start=_stamp(msg.start), end=_stamp(msg.end),
                planning_time=msg.planning_time, attempts=msg.attempts,
                cartesian_fraction=msg.cartesian_fraction, success=msg.success,
                message=msg.message, planned=_planned(msg.planned)))
        elif topic == TOPIC_TF_STATIC:
            static_edges.extend(_tf_edges(msg))
        elif topic == TOPIC_TF:
            edges = _tf_edges(msg)
            if edges:
                tf_msgs.append(TfMessage(stamp=_stamp(msg.transforms[0].header.stamp), edges=edges))

    t = np.asarray(js_t)
    q = np.asarray(js_q)
    order = np.argsort(t, kind="stable")
    t, q = t[order], q[order]
    # Muestras con la misma marca (p. ej. repetidas por el puente): se queda la primera
    keep = np.concatenate([[True], np.diff(t) > 0]) if len(t) else np.array([], bool)
    events.sort(key=lambda e: e.start)

    return ExperimentData(name=bag_dir.name, joints=JointSamples(t=t[keep], q=q[keep]),
                          events=events, static_edges=static_edges, tf=tf_msgs)
