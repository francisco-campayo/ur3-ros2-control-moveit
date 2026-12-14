"""Métricas de trayectorias (Fase 3A.3).

Funciones puras con numpy: no dependen de ROS ni del robot. Trabajan con
arrays de posiciones del TCP (N, 3) en metros, articulaciones (N, 6) en
radianes y tiempos (N,) en segundos. Se validan con datos sintéticos en
test/test_metrics.py.
"""

from __future__ import annotations

import numpy as np

# Umbral para decidir que el robot se mueve (rad, norma infinito respecto al
# estado inicial/final). Por encima del ruido de Gazebo y muy por debajo de
# cualquier movimiento real.
MOTION_EPS_RAD = 1e-4


# ---------------------------------------------------------------------------
# Longitudes
# ---------------------------------------------------------------------------

def path_length(points: np.ndarray) -> float:
    """Longitud de una polilínea (suma de las distancias entre puntos)."""
    points = np.asarray(points, dtype=float)
    if len(points) < 2:
        return 0.0
    return float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum())


def joint_path_length(q: np.ndarray) -> float:
    """Recorrido articular total: suma sobre las articulaciones de sum|dq|."""
    q = np.asarray(q, dtype=float)
    if len(q) < 2:
        return 0.0
    return float(np.abs(np.diff(q, axis=0)).sum())


# ---------------------------------------------------------------------------
# Distancias geométricas
# ---------------------------------------------------------------------------

def point_to_line_distance(points: np.ndarray, a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Distancia de cada punto a la RECTA infinita que pasa por a y b.

    Si a y b coinciden (tramo de longitud ~0) devuelve la distancia a a.
    """
    points = np.atleast_2d(np.asarray(points, dtype=float))
    a = np.asarray(a, dtype=float)
    d = np.asarray(b, dtype=float) - a
    norm = np.linalg.norm(d)
    if norm < 1e-12:
        return np.linalg.norm(points - a, axis=1)
    u = d / norm
    rel = points - a
    return np.linalg.norm(rel - np.outer(rel @ u, u), axis=1)


def point_to_polyline_distance(points: np.ndarray, polyline: np.ndarray,
                               chunk: int = 2048) -> np.ndarray:
    """Distancia mínima de cada punto a una polilínea (a cualquiera de sus segmentos).

    Se procesa por bloques para no crear matrices enormes (N x M x 3).
    """
    points = np.atleast_2d(np.asarray(points, dtype=float))
    poly = np.atleast_2d(np.asarray(polyline, dtype=float))
    if len(poly) == 1:
        return np.linalg.norm(points - poly[0], axis=1)

    a = poly[:-1]                      # (M, 3) inicio de cada segmento
    d = poly[1:] - a                   # (M, 3)
    dd = np.einsum("ij,ij->i", d, d)   # (M,)
    dd_safe = np.where(dd > 1e-24, dd, 1.0)

    out = np.empty(len(points))
    for s in range(0, len(points), chunk):
        p = points[s:s + chunk]                                   # (n, 3)
        rel = p[:, None, :] - a[None, :, :]                       # (n, M, 3)
        t = np.einsum("nmk,mk->nm", rel, d) / dd_safe             # (n, M)
        t = np.clip(np.where(dd > 1e-24, t, 0.0), 0.0, 1.0)
        closest = a[None] + t[..., None] * d[None]                # (n, M, 3)
        dist = np.linalg.norm(p[:, None, :] - closest, axis=2)    # (n, M)
        out[s:s + chunk] = dist.min(axis=1)
    return out


def resample_by_arc_length(points: np.ndarray, n: int = 200) -> np.ndarray:
    """Remuestrea una polilínea en n puntos equiespaciados por longitud de arco.

    Así se pueden comparar punto a punto dos caminos recorridos a distinta
    velocidad o con distinto número de muestras.
    """
    points = np.asarray(points, dtype=float)
    if len(points) == 0:
        raise ValueError("Camino vacío")
    seg = np.linalg.norm(np.diff(points, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    if s[-1] < 1e-12:
        return np.repeat(points[:1], n, axis=0)
    # Quita muestras repetidas (robot parado): s debe ser estrictamente creciente
    keep = np.concatenate([[True], seg > 1e-12])
    s, points = s[keep], points[keep]
    target = np.linspace(0.0, s[-1], n)
    return np.column_stack([np.interp(target, s, points[:, k]) for k in range(points.shape[1])])


def path_deviation(path_a: np.ndarray, path_b: np.ndarray, n: int = 200) -> tuple[float, float]:
    """Diferencia entre dos caminos: (media, máxima) de la distancia punto a punto
    tras remuestrear ambos por longitud de arco."""
    ra = resample_by_arc_length(path_a, n)
    rb = resample_by_arc_length(path_b, n)
    dist = np.linalg.norm(ra - rb, axis=1)
    return float(dist.mean()), float(dist.max())


# ---------------------------------------------------------------------------
# Orientación
# ---------------------------------------------------------------------------

def tilt_from_down_deg(rotations: np.ndarray) -> np.ndarray:
    """Ángulo (grados) entre el eje Z de la herramienta y la vertical hacia abajo.

    rotations: (N, 3, 3) o (N, 4, 4). El eje Z de la herramienta es la tercera
    columna; su componente z vale -1 cuando apunta justo hacia abajo.
    """
    r = np.asarray(rotations, dtype=float)
    zz = r[..., 2, 2]
    return np.degrees(np.arccos(np.clip(-zz, -1.0, 1.0)))


# ---------------------------------------------------------------------------
# Tiempo
# ---------------------------------------------------------------------------

def motion_window(q: np.ndarray, eps: float = MOTION_EPS_RAD) -> tuple[int, int] | None:
    """Índices [i0, i1] del tramo en que el robot se mueve.

    i0: primera muestra que se separa más de eps del estado INICIAL.
    i1: última muestra que está a más de eps del estado FINAL, +1.
    Devuelve None si el robot no se mueve (p. ej. fase de la ventosa).

    Comparar contra los estados extremos (y no contra la velocidad) hace la
    detección inmune al ruido de derivar posiciones.
    """
    q = np.asarray(q, dtype=float)
    if len(q) < 2:
        return None
    away_start = np.abs(q - q[0]).max(axis=1) > eps
    away_end = np.abs(q - q[-1]).max(axis=1) > eps
    if not away_start.any() or not away_end.any():
        return None
    i0 = int(np.argmax(away_start))
    i1 = int(len(q) - 1 - np.argmax(away_end[::-1])) + 1
    i1 = min(i1, len(q) - 1)
    if i1 <= i0:
        return None
    # Una muestra antes del despegue: el movimiento empieza entre i0-1 e i0
    return max(i0 - 1, 0), i1


def motion_duration(t: np.ndarray, q: np.ndarray, eps: float = MOTION_EPS_RAD) -> float:
    """Duración del movimiento (s) según motion_window. 0 si no hay movimiento."""
    w = motion_window(q, eps)
    if w is None:
        return 0.0
    return float(t[w[1]] - t[w[0]])


def densify_joint_trajectory(t: np.ndarray, q: np.ndarray, dt: float = 0.002,
                             qd: np.ndarray | None = None) -> tuple[np.ndarray, np.ndarray]:
    """Rellena una trayectoria planificada cada dt segundos.

    Los puntos planificados están separados ~0.1 s (TOTG); entre ellos el
    controlador de trayectorias interpola con splines usando posiciones y
    velocidades. Si se dan las velocidades (qd) se usa la misma idea, un spline
    cúbico de Hermite por tramo; si no, interpolación lineal en articulares.
    """
    t = np.asarray(t, dtype=float)
    q = np.asarray(q, dtype=float)
    if len(t) < 2:
        return t.copy(), q.copy()
    tt = np.arange(t[0], t[-1], dt)
    tt = np.append(tt, t[-1]) if (len(tt) == 0 or tt[-1] < t[-1]) else tt
    if qd is None or np.shape(qd) != q.shape:
        qq = np.column_stack([np.interp(tt, t, q[:, k]) for k in range(q.shape[1])])
        return tt, qq
    qd = np.asarray(qd, dtype=float)
    seg = np.clip(np.searchsorted(t, tt, side="right") - 1, 0, len(t) - 2)
    h = (t[seg + 1] - t[seg])[:, None]
    s = ((tt - t[seg])[:, None]) / np.where(h > 0, h, 1.0)
    h00 = 2 * s**3 - 3 * s**2 + 1
    h10 = s**3 - 2 * s**2 + s
    h01 = -2 * s**3 + 3 * s**2
    h11 = s**3 - s**2
    qq = h00 * q[seg] + h10 * h * qd[seg] + h01 * q[seg + 1] + h11 * h * qd[seg + 1]
    return tt, qq


def interpolate_joints(t: np.ndarray, q: np.ndarray, t_query: np.ndarray) -> np.ndarray:
    """Interpola las articulaciones en los instantes t_query (lineal)."""
    t = np.asarray(t, dtype=float)
    q = np.asarray(q, dtype=float)
    return np.column_stack([np.interp(t_query, t, q[:, k]) for k in range(q.shape[1])])


# ---------------------------------------------------------------------------
# Resúmenes
# ---------------------------------------------------------------------------

def stats(values: np.ndarray) -> dict:
    """Media, desviación típica, mínimo y máximo (NaN si no hay datos)."""
    v = np.asarray(values, dtype=float)
    v = v[np.isfinite(v)]
    if len(v) == 0:
        return {"mean": np.nan, "std": np.nan, "min": np.nan, "max": np.nan, "n": 0}
    return {"mean": float(v.mean()), "std": float(v.std(ddof=1)) if len(v) > 1 else 0.0,
            "min": float(v.min()), "max": float(v.max()), "n": int(len(v))}
