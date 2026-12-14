"""Test del análisis completo con un experimento sintético (sin bag ni simulador).

Se fabrica un pick & place de 3 ciclos en el que el robot ejecuta EXACTAMENTE
lo planificado. Por tanto: error de seguimiento 0, duraciones iguales, FK igual
a /tf y, entre los ciclos 1 y 3 (mismo sentido), repetibilidad 0.
"""

import math

import numpy as np
import pytest

from my_ur_control.ur_kinematics import Pose, URKinematicsModel
from ur3_analysis.bag_reader import (ExperimentData, JointSamples, PhaseEventData,
                                     PlannedTrajectory, TfMessage)
from ur3_analysis.experiment import analyze
from ur3_analysis.kinematics import TcpKinematics, make_transform
from ur3_analysis.report import write_report

# UR3 nominal (valores aproximados de default_kinematics.yaml; basta con que sea coherente)
UR3 = URKinematicsModel(joint_origins=(
    Pose(0, 0, 0.1519, 0, 0, 0),
    Pose(0, 0, 0, math.pi / 2, 0, 0),
    Pose(-0.24365, 0, 0, 0, 0, 0),
    Pose(-0.21325, 0, 0.11235, 0, 0, 0),
    Pose(0, -0.08535, 0, math.pi / 2, 0, 0),
    Pose(0, 0.0819, 0, math.pi / 2, math.pi, math.pi),
), calibration_hash="nominal", source_file="test")

READY = np.array([0.4, -1.57, 1.57, -1.57, -1.57, 0.0])
A = READY + [0.3, 0.2, -0.2, 0.0, 0.0, 0.0]
B = READY + [-0.3, 0.2, -0.2, 0.0, 0.0, 0.0]
DT = 0.002
T_TOOL = make_transform((0, 0, 0.1173), (0, 0, 0, 1))


def build_experiment():
    t_all, q_all, events = [], [], []
    clock = [10.0]
    q_now = [READY.copy()]

    def hold(seconds):
        n = int(round(seconds / DT))
        for _ in range(n):
            clock[0] += DT
            t_all.append(clock[0])
            q_all.append(q_now[0].copy())

    def move(cycle, name, kind, target, duration):
        start = clock[0]
        hold(0.2)                                   # "planificación": robot parado
        tp = np.arange(0, duration + 1e-9, 0.1)     # trayectoria planificada (puntos sueltos)
        s = 0.5 - 0.5 * np.cos(np.pi * tp / duration)
        qp = q_now[0] + np.outer(s, target - q_now[0])
        sd = 0.5 * np.pi / duration * np.sin(np.pi * tp / duration)
        qdp = np.outer(sd, target - q_now[0])
        # Ejecución exacta, muestreada a 500 Hz
        te = np.arange(DT, duration + 1e-9, DT)
        se = 0.5 - 0.5 * np.cos(np.pi * te / duration)
        q0 = q_now[0].copy()
        for ti, si in zip(te, se):
            t_all.append(clock[0] + ti)
            q_all.append(q0 + si * (target - q0))
        clock[0] += te[-1]
        q_now[0] = target.copy()
        hold(0.1)
        events.append(PhaseEventData(cycle, name, kind, "rrtconnect", start, clock[0], 0.05, 1,
                                     -1.0, True, "", PlannedTrajectory(tp, qp, qdp)))

    def gripper(cycle, name):
        start = clock[0]
        hold(0.5)
        events.append(PhaseEventData(cycle, name, "gripper", "rrtconnect", start, clock[0],
                                     0.0, 0, -1.0, True, "", None))

    move(0, "HOME inicial", "home", READY + [0, 0, 0, 0, 0, 0.0], 0.5)
    for c in (1, 2, 3):
        frm, to = (A, B) if c % 2 == 1 else (B, A)
        move(c, "TRÁNSITO sobre PICK (libre)", "free", frm, 2.0)
        gripper(c, "COGER (vacío ON)")
        move(c, "TRÁNSITO sobre PLACE (libre, con la pieza)", "free", to, 2.0)
        gripper(c, "SOLTAR (vacío OFF)")
    move(0, "HOME final", "home", READY, 2.0)

    t = np.array(t_all)
    q = np.array(q_all)
    static = [("world", "base_link", np.eye(4)), ("tool0", "tcp", T_TOOL)]
    kin = TcpKinematics(UR3)
    tf = [TfMessage(stamp=float(t[i]), edges=[("base_link", "tool0", kin.tool0(q[i:i + 1])[0])])
          for i in range(0, len(t), 25)]
    return ExperimentData(name="synthetic", joints=JointSamples(t, q), events=events,
                          static_edges=static, tf=tf)


@pytest.fixture(scope="module")
def results():
    return analyze(build_experiment(), UR3)


def test_summary(results):
    assert results.cycles == 3
    assert results.tool_offset == pytest.approx([0, 0, 0.1173])
    assert results.planners == ["rrtconnect"]
    assert results.warnings == []


def test_exact_execution_has_no_tracking_error(results):
    mov = results.phases.dropna(subset=["tracking_max_mm"])
    # Se mueven: tramos 1 y 2 del ciclo 1, el tramo con pieza de los ciclos 2 y 3 y
    # el HOME final. HOME inicial (ya está en ready) y el primer tránsito de los
    # ciclos 2 y 3 (ya está encima) no mueven el robot.
    assert len(mov) == 5
    assert mov["tracking_max_mm"].max() < 0.05
    assert mov["final_error_mm"].max() < 0.05
    assert mov["duration_ratio"].to_numpy() == pytest.approx(1.0, abs=0.01)


def test_cycle_times(results):
    ct = results.cycle_times
    assert list(ct["direction"]) == ["A→B", "B→A", "A→B"]
    # Ciclo 1: 2 movimientos de 2 s; ciclos 2 y 3: 1 (el primer tránsito no se mueve).
    # La detección por umbral recorta unos ms en el arranque y la parada suaves.
    assert ct["motion_time_s"].to_numpy() == pytest.approx([4.0, 2.0, 2.0], abs=0.1)
    assert ct["gripper_time_s"].to_numpy() == pytest.approx([1.0, 1.0, 1.0], abs=0.01)


def test_repeatability_same_direction(results):
    rep = results.repeatability
    carry = rep[(rep["label"] == "T·PLACE (libre+pieza)") & (rep["direction"] == "A→B")].iloc[0]
    assert carry["cycles"] == "1,3" and carry["n_pairs"] == 1
    assert carry["dev_max_mm"] == pytest.approx(0.0, abs=1e-6)
    # El primer tramo del ciclo 1 sale de HOME y el del 3 ya está encima de A:
    # no son comparables (el del 3 ni siquiera se mueve)
    first = rep[(rep["label"] == "T·PICK (libre)") & (rep["direction"] == "A→B")].iloc[0]
    assert first["n_pairs"] == 0


def test_fk_matches_tf(results):
    assert results.tf_check["n"] > 50
    assert results.tf_check["max_mm"] < 0.01


def test_report_is_written(results, tmp_path):
    report = write_report(results, tmp_path / "synthetic")
    text = report.read_text(encoding="utf-8")
    assert "Repetibilidad" in text and "Tiempos por ciclo" in text
    for name in ("metrics.csv", "cycles.csv", "tcp_paths.png", "cycle_times.png",
                 "durations.png", "tracking.png", "repeatability.png"):
        assert (tmp_path / "synthetic" / name).exists(), name
