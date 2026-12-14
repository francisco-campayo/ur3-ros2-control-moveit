"""Análisis de un experimento: de ExperimentData a tablas de métricas.

No depende de ROS: recibe los datos ya leídos (bag_reader.read_experiment) y
el modelo cinemático, así que se prueba con experimentos sintéticos.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from itertools import combinations

import numpy as np
import pandas as pd

from . import metrics as m
from .bag_reader import ExperimentData, PhaseEventData
from .kinematics import TcpKinematics, lookup_transform

MOVING_KINDS = ("free", "linear", "home")

# Repetibilidad: dos tramos son comparables si empiezan y acaban en el mismo
# sitio (tolerancia) y se mueven algo de verdad (longitud mínima).
SAME_ENDPOINT_TOL_M = 0.005
MIN_SEGMENT_LENGTH_M = 0.01

DENSIFY_DT = 0.002  # s, relleno de la trayectoria planificada


@dataclass
class PhasePaths:
    """Caminos del TCP de una fase (para las gráficas)."""
    executed: np.ndarray       # (N, 3) solo la ventana de movimiento
    planned: np.ndarray | None  # (M, 3) planificado, densificado
    q_executed: np.ndarray     # (N, 6)


@dataclass
class ExperimentResults:
    name: str
    planners: list[str]
    cycles: int
    tool_offset: np.ndarray            # tool0 -> tcp (m), en el marco de tool0
    phases: pd.DataFrame               # una fila por evento
    cycle_times: pd.DataFrame          # una fila por ciclo
    repeatability: pd.DataFrame        # una fila por grupo (fase, sentido)
    repeat_pairs: pd.DataFrame         # una fila por pareja comparada
    tf_check: dict
    paths: dict[int, PhasePaths]       # índice de evento -> caminos
    warnings: list[str] = field(default_factory=list)


def short_label(phase: str) -> str:
    """Nombre corto de una fase para gráficas y tablas estrechas."""
    s = phase
    for long, short in (("(bajada recta desde tránsito)", "↓"), ("(bajada recta)", "↓"),
                        ("(subida recta)", "↑"), ("(libre, con la pieza)", "(libre+pieza)"),
                        ("TRÁNSITO sobre ", "T·"), ("(vacío ON)", "ON"), ("(vacío OFF)", "OFF")):
        s = s.replace(long, short)
    return " ".join(s.split())


def build_kinematics(data: ExperimentData, model, warnings: list[str],
                     world_frame: str = "world", base_frame: str = "base_link",
                     tool0_frame: str = "tool0", tcp_frame: str = "tcp") -> TcpKinematics:
    """FK del TCP con tool0->tcp y world->base_link leídos de /tf_static."""
    try:
        T_tool0_tcp = lookup_transform(data.static_edges, tool0_frame, tcp_frame)
    except KeyError:
        warnings.append(f"/tf_static no tiene {tool0_frame}->{tcp_frame}: se usa tool0 como TCP")
        T_tool0_tcp = np.eye(4)
    try:
        T_world_base = lookup_transform(data.static_edges, world_frame, base_frame)
    except KeyError:
        warnings.append(f"/tf_static no tiene {world_frame}->{base_frame}: se toma identidad")
        T_world_base = np.eye(4)
    return TcpKinematics(model, T_tool0_tcp=T_tool0_tcp, T_base_robot=T_world_base)


def _event_samples(data: ExperimentData, ev: PhaseEventData) -> np.ndarray:
    t = data.joints.t
    return np.nonzero((t >= ev.start) & (t <= ev.end))[0]


def _analyze_event(k: int, ev: PhaseEventData, data: ExperimentData,
                   kin: TcpKinematics) -> tuple[dict, PhasePaths | None]:
    row = {
        "event": k, "cycle": ev.cycle, "phase": ev.phase, "label": short_label(ev.phase),
        "kind": ev.kind, "planner": ev.planner, "success": ev.success, "message": ev.message,
        "phase_time_s": ev.end - ev.start, "planning_time_s": ev.planning_time,
        "attempts": ev.attempts,
        "cartesian_fraction": ev.cartesian_fraction if ev.cartesian_fraction >= 0 else np.nan,
    }
    idx = _event_samples(data, ev)
    if ev.kind not in MOVING_KINDS or len(idx) < 2:
        row["exec_duration_s"] = 0.0
        return row, None

    t_e, q_e = data.joints.t[idx], data.joints.q[idx]
    window = m.motion_window(q_e)
    if window is None:
        row["exec_duration_s"] = 0.0
        return row, None
    i0, i1 = window
    t_w, q_w = t_e[i0:i1 + 1], q_e[i0:i1 + 1]
    T_w = kin.tcp(q_w)
    p_w = T_w[:, :3, 3]

    row.update({
        "exec_duration_s": float(t_w[-1] - t_w[0]),
        "exec_length_m": m.path_length(p_w),
        "exec_joint_length_rad": m.joint_path_length(q_w),
        "max_tilt_deg": float(m.tilt_from_down_deg(T_w).max()),
        "n_samples": int(len(t_w)),
    })

    plan_p = None
    if ev.planned is not None and len(ev.planned.t) >= 2:
        tt, qq = m.densify_joint_trajectory(ev.planned.t, ev.planned.q, DENSIFY_DT,
                                             qd=ev.planned.qd)
        plan_p = kin.tcp_positions(qq)
        tracking = m.point_to_polyline_distance(p_w, plan_p)
        row.update({
            # Misma detección de movimiento que en lo ejecutado: comparables
            "planned_duration_s": m.motion_duration(tt, qq),
            "planned_length_m": m.path_length(plan_p),
            "planned_joint_length_rad": m.joint_path_length(qq),
            "tracking_max_mm": 1e3 * float(tracking.max()),
            "tracking_mean_mm": 1e3 * float(tracking.mean()),
            "final_error_mm": 1e3 * float(np.linalg.norm(p_w[-1] - plan_p[-1])),
        })
        if row["planned_duration_s"] > 0:
            row["duration_ratio"] = row["exec_duration_s"] / row["planned_duration_s"]
        if ev.kind == "linear":
            a, b = plan_p[0], plan_p[-1]
            dev_plan = m.point_to_line_distance(plan_p, a, b)
            dev_exec = m.point_to_line_distance(p_w, a, b)
            row.update({
                "line_dev_planned_max_mm": 1e3 * float(dev_plan.max()),
                "line_dev_planned_mean_mm": 1e3 * float(dev_plan.mean()),
                "line_dev_exec_max_mm": 1e3 * float(dev_exec.max()),
                "line_dev_exec_mean_mm": 1e3 * float(dev_exec.mean()),
            })
    return row, PhasePaths(executed=p_w, planned=plan_p, q_executed=q_w)


def _cycle_times(phases: pd.DataFrame, events: list[PhaseEventData]) -> pd.DataFrame:
    rows = []
    for c in sorted({e.cycle for e in events if e.cycle > 0}):
        evs = [e for e in events if e.cycle == c]
        sub = phases[phases["cycle"] == c]
        rows.append({
            "cycle": c,
            "direction": "A→B" if c % 2 == 1 else "B→A",
            "cycle_time_s": max(e.end for e in evs) - min(e.start for e in evs),
            "motion_time_s": float(sub["exec_duration_s"].sum()),
            "gripper_time_s": float(sub.loc[sub["kind"] == "gripper", "phase_time_s"].sum()),
            "planning_time_s": float(sub["planning_time_s"].sum()),
            "attempts": int(sub["attempts"].sum()),
            "success": bool(sub["success"].all()),
        })
    return pd.DataFrame(rows)


def _repeatability(phases: pd.DataFrame, paths: dict[int, PhasePaths]) -> tuple[pd.DataFrame, pd.DataFrame]:
    """Compara el mismo tramo en ciclos con el mismo sentido (1-3-5..., 2-4-6...)."""
    groups, pairs = [], []
    moving = phases[(phases["cycle"] > 0) & phases["kind"].isin(["free", "linear"])]
    for (phase, direction), sub in moving.groupby(
            [moving["phase"], np.where(moving["cycle"] % 2 == 1, "A→B", "B→A")], sort=False):
        segs = [(int(r.cycle), paths[int(r.event)]) for r in sub.itertuples()
                if int(r.event) in paths and m.path_length(paths[int(r.event)].executed) >= MIN_SEGMENT_LENGTH_M]
        # Fases del grupo en las que el robot no se mueve (o casi): no se comparan
        no_motion = len(sub) - len(segs)
        n_pairs, dev_mean, dev_max, jdev_max = 0, [], [], []
        excluded = 0
        for (ca, pa), (cb, pb) in combinations(segs, 2):
            ea, eb = pa.executed, pb.executed
            if (np.linalg.norm(ea[0] - eb[0]) > SAME_ENDPOINT_TOL_M
                    or np.linalg.norm(ea[-1] - eb[-1]) > SAME_ENDPOINT_TOL_M):
                excluded += 1
                continue
            mean_d, max_d = m.path_deviation(ea, eb)
            _, jmax = m.path_deviation(pa.q_executed, pb.q_executed)
            n_pairs += 1
            dev_mean.append(mean_d)
            dev_max.append(max_d)
            jdev_max.append(jmax)
            pairs.append({"phase": phase, "label": short_label(phase), "direction": direction,
                          "cycle_a": ca, "cycle_b": cb, "dev_mean_mm": 1e3 * mean_d,
                          "dev_max_mm": 1e3 * max_d, "joint_dev_max_rad": jmax})
        lengths = [m.path_length(p.executed) for _, p in segs]
        groups.append({
            "phase": phase, "label": short_label(phase), "kind": sub["kind"].iloc[0],
            "direction": direction, "cycles": ",".join(str(c) for c, _ in segs),
            "n_segments": len(segs), "no_motion": no_motion, "n_pairs": n_pairs, "pairs_excluded": excluded,
            "length_mean_m": float(np.mean(lengths)) if lengths else np.nan,
            "length_std_m": float(np.std(lengths, ddof=1)) if len(lengths) > 1 else np.nan,
            "dev_mean_mm": 1e3 * float(np.mean(dev_mean)) if dev_mean else np.nan,
            "dev_max_mm": 1e3 * float(np.max(dev_max)) if dev_max else np.nan,
            "joint_dev_max_rad": float(np.max(jdev_max)) if jdev_max else np.nan,
        })
    return pd.DataFrame(groups), pd.DataFrame(pairs)


def tf_cross_check(data: ExperimentData, kin: TcpKinematics,
                   base_frame: str = "base_link", tool0_frame: str = "tool0",
                   max_messages: int = 400) -> dict:
    """Compara la FK (tool0) con la de robot_state_publisher (/tf) en los mismos instantes.

    /tf trae las articulaciones móviles; /tf_static las fijas. Se componen para
    obtener base_link->tool0 y se compara con la FK evaluada en /joint_states
    interpolado a esa marca de tiempo. Una discrepancia de más de unas décimas
    de mm indicaría un error en la cinemática o en el orden de las articulaciones.
    """
    t_js = data.joints.t
    msgs = [tf for tf in data.tf if t_js[0] <= tf.stamp <= t_js[-1]] if len(t_js) else []
    if not msgs:
        return {"n": 0, "mean_mm": np.nan, "max_mm": np.nan}
    if len(msgs) > max_messages:   # basta una muestra repartida por todo el experimento
        msgs = [msgs[i] for i in np.linspace(0, len(msgs) - 1, max_messages).astype(int)]
    stamps, T_tf = [], []
    for tf in msgs:
        try:
            T_tf.append(lookup_transform(data.static_edges + tf.edges, base_frame, tool0_frame))
            stamps.append(tf.stamp)
        except KeyError:
            continue
    if not stamps:
        return {"n": 0, "mean_mm": np.nan, "max_mm": np.nan}
    q = m.interpolate_joints(t_js, data.joints.q, np.array(stamps))
    err = np.linalg.norm(kin.tool0(q)[:, :3, 3] - np.array(T_tf)[:, :3, 3], axis=1)
    return {"n": len(stamps), "mean_mm": 1e3 * float(err.mean()), "max_mm": 1e3 * float(err.max())}


def analyze(data: ExperimentData, model) -> ExperimentResults:
    """Calcula todas las métricas de un experimento."""
    warnings: list[str] = []
    kin = build_kinematics(data, model, warnings)

    rows, paths = [], {}
    for k, ev in enumerate(data.events):
        row, p = _analyze_event(k, ev, data, kin)
        rows.append(row)
        if p is not None:
            paths[k] = p
    phases = pd.DataFrame(rows)

    failed = phases[~phases["success"]]
    for r in failed.itertuples():
        warnings.append(f"Fase fallida (ciclo {r.cycle}) '{r.phase}': {r.message}")

    cycle_times = _cycle_times(phases, data.events)
    repeat, repeat_pairs = _repeatability(phases, paths)
    tf_check = tf_cross_check(data, kin)
    if tf_check["n"] and tf_check["max_mm"] > 0.5:
        warnings.append(f"La FK difiere de /tf hasta {tf_check['max_mm']:.2f} mm: revisar cinemática")

    return ExperimentResults(
        name=data.name,
        planners=sorted({e.planner for e in data.events}),
        cycles=int(cycle_times["cycle"].max()) if len(cycle_times) else 0,
        tool_offset=kin.T_tool0_tcp[:3, 3].copy(),
        phases=phases, cycle_times=cycle_times, repeatability=repeat,
        repeat_pairs=repeat_pairs, tf_check=tf_check, paths=paths, warnings=warnings)
