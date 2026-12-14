"""Tests de metrics.py con datos sintéticos (sin ROS ni simulador)."""

import numpy as np
import pytest

from ur3_analysis import metrics as m


def line(a, b, n=50):
    return np.linspace(a, b, n)


def test_path_length_square():
    sq = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 0]], float)
    assert m.path_length(sq) == pytest.approx(4.0)
    assert m.path_length(sq[:1]) == 0.0


def test_joint_path_length_sums_all_joints():
    q = np.zeros((3, 6))
    q[1, 0] = 0.5      # j0 sube 0.5
    q[2, 0] = 0.0      # y vuelve: 1.0 en total
    q[2, 3] = -0.2     # j3 baja 0.2
    assert m.joint_path_length(q) == pytest.approx(1.2)


def test_point_on_straight_line_has_zero_deviation():
    p = line([0.3, 0.15, 0.25], [0.3, 0.15, 0.05])
    d = m.point_to_line_distance(p, p[0], p[-1])
    assert d.max() == pytest.approx(0.0, abs=1e-12)


def test_point_to_line_known_offset():
    d = m.point_to_line_distance(np.array([[0.5, 0.002, 0.0]]), [0, 0, 0], [1, 0, 0])
    assert d[0] == pytest.approx(0.002)


def test_point_to_polyline_inside_and_beyond_ends():
    poly = np.array([[0, 0, 0], [1, 0, 0]], float)
    pts = np.array([[0.5, 0.2, 0], [2.0, 0, 0], [-1.0, 0, 0]])
    d = m.point_to_polyline_distance(pts, poly)
    assert d == pytest.approx([0.2, 1.0, 1.0])


def test_point_to_polyline_chunks_match():
    rng = np.random.default_rng(0)
    poly = np.cumsum(rng.normal(size=(40, 3)), axis=0)
    pts = rng.normal(size=(500, 3))
    assert m.point_to_polyline_distance(pts, poly, chunk=7) == pytest.approx(
        m.point_to_polyline_distance(pts, poly, chunk=10000))


def test_arc_deviation_equals_sagitta():
    # Arco de radio R y ángulo theta: la flecha respecto a la cuerda es R(1 - cos(theta/2))
    R, theta = 0.2, np.radians(60)
    a = np.linspace(-theta / 2, theta / 2, 2001)
    arc = np.column_stack([R * np.sin(a), R * np.cos(a), np.zeros_like(a)])
    d = m.point_to_line_distance(arc, arc[0], arc[-1])
    assert d.max() == pytest.approx(R * (1 - np.cos(theta / 2)), rel=1e-6)


def test_resample_is_independent_of_sampling():
    dense = line([0, 0, 0], [0.3, 0, 0], 1000)
    sparse = line([0, 0, 0], [0.3, 0, 0], 7)
    mean_d, max_d = m.path_deviation(dense, sparse)
    assert max_d == pytest.approx(0.0, abs=1e-12)


def test_resample_ignores_stops():
    p = line([0, 0, 0], [0.1, 0, 0], 20)
    stopped = np.vstack([p[:10], np.repeat(p[9:10], 30, axis=0), p[10:]])
    assert m.path_deviation(p, stopped)[1] == pytest.approx(0.0, abs=1e-12)


def test_path_deviation_of_shifted_copy():
    p = line([0, 0, 0], [0.3, 0, 0])
    mean_d, max_d = m.path_deviation(p, p + [0, 0.002, 0])
    assert mean_d == pytest.approx(0.002)
    assert max_d == pytest.approx(0.002)


def test_tilt_from_down():
    down = np.diag([1.0, -1.0, -1.0])        # giro de pi en X: Z hacia abajo
    up = np.eye(3)
    a = np.radians(10)
    tilted = down @ np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
    assert m.tilt_from_down_deg(np.stack([down, up, tilted])) == pytest.approx([0, 180, 10])


def test_motion_window_and_duration():
    t = np.arange(0, 3.0, 0.002)
    q = np.zeros((len(t), 6))
    moving = (t >= 1.0) & (t <= 2.0)
    q[moving, 2] = (t[moving] - 1.0) * 0.5
    q[t > 2.0, 2] = 0.5
    assert m.motion_duration(t, q) == pytest.approx(1.0, abs=0.01)


def test_motion_window_none_when_static():
    q = np.zeros((100, 6)) + 1e-6 * np.random.default_rng(1).normal(size=(100, 6))
    assert m.motion_window(q) is None
    assert m.motion_duration(np.arange(100) * 0.002, q) == 0.0


def test_densify_keeps_endpoints_and_is_linear():
    t = np.array([0.0, 1.0])
    q = np.array([[0.0] * 6, [1.0] * 6])
    tt, qq = m.densify_joint_trajectory(t, q, dt=0.01)
    assert tt[0] == 0.0 and tt[-1] == 1.0
    assert qq[-1] == pytest.approx(q[-1])
    assert np.allclose(qq[:, 0], tt)


def test_stats():
    s = m.stats([1.0, 2.0, 3.0, np.nan])
    assert s["n"] == 3 and s["mean"] == pytest.approx(2.0) and s["max"] == 3.0
    assert m.stats([])["n"] == 0


def test_densify_hermite_reproduces_cubic():
    # Un polinomio cúbico es exacto con Hermite a partir de posiciones y velocidades
    t = np.array([0.0, 0.4, 1.0])
    f = lambda x: 2 * x**3 - 3 * x**2 + 0.5 * x            # noqa: E731
    df = lambda x: 6 * x**2 - 6 * x + 0.5                  # noqa: E731
    q = np.column_stack([f(t)] * 6)
    qd = np.column_stack([df(t)] * 6)
    tt, qq = m.densify_joint_trajectory(t, q, dt=0.01, qd=qd)
    assert qq[:, 0] == pytest.approx(f(tt), abs=1e-12)
