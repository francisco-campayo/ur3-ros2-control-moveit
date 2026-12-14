"""Informe de un experimento: report.md + metrics.csv + gráficas PNG."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pandas as pd

from .experiment import ExperimentResults

# Paleta categórica validada (orden fijo, nunca cíclico) y tintas de texto
C1, C2, C3 = "#257de0", "#f47230", "#00b894"
CATEGORICAL = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]
NEUTRAL = "#9c9c9c"
TEXT, TEXT2, GRID = "#191919", "#666666", "#e6e6e6"
DIRECTION_COLOR = {"A→B": C1, "B→A": C2}


def _plt():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({
        "figure.dpi": 110, "savefig.dpi": 110, "font.size": 9,
        "axes.edgecolor": GRID, "axes.labelcolor": TEXT2, "axes.titlecolor": TEXT,
        "axes.titlesize": 10, "axes.grid": True, "axes.axisbelow": True, "grid.color": GRID, "grid.linewidth": 0.6,
        "xtick.color": TEXT2, "ytick.color": TEXT2, "axes.spines.top": False,
        "axes.spines.right": False, "legend.frameon": False, "lines.linewidth": 2,
    })
    return plt


# ---------------------------------------------------------------------------
# Gráficas
# ---------------------------------------------------------------------------

def plot_tcp_paths(res: ExperimentResults, path: Path) -> None:
    """Caminos del TCP ejecutados: vista superior (x-y) y lateral (y-z), por sentido."""
    plt = _plt()
    fig, axes = plt.subplots(1, 2, figsize=(10, 4.2))
    seen = set()
    for k, p in res.paths.items():
        row = res.phases.loc[res.phases["event"] == k].iloc[0]
        if row["cycle"] == 0:
            color, label = NEUTRAL, "HOME"
        else:
            label = "A→B" if row["cycle"] % 2 == 1 else "B→A"
            color = DIRECTION_COLOR[label]
        lbl = label if label not in seen else None
        seen.add(label)
        axes[0].plot(p.executed[:, 0], p.executed[:, 1], color=color, lw=1.5, label=lbl)
        axes[1].plot(p.executed[:, 1], p.executed[:, 2], color=color, lw=1.5)
    axes[0].set(title="Vista superior", xlabel="x [m]", ylabel="y [m]")
    axes[1].set(title="Vista lateral", xlabel="y [m]", ylabel="z [m]")
    for ax in axes:
        ax.set_aspect("equal", adjustable="datalim")
    axes[0].legend(loc="upper center", bbox_to_anchor=(0.5, -0.15), ncol=3)
    fig.suptitle(f"TCP ejecutado — {res.name}", color=TEXT)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def plot_cycle_times(res: ExperimentResults, path: Path) -> None:
    """Tiempo de cada ciclo (simulación): movimiento, ventosa y robot parado."""
    plt = _plt()
    ct = res.cycle_times
    fig, ax = plt.subplots(figsize=(max(4.5, 0.7 * len(ct) + 2.5), 3.6))
    x = np.arange(len(ct))
    motion = ct["motion_time_s"].to_numpy()
    grip = ct["gripper_time_s"].to_numpy()
    rest = np.clip(ct["cycle_time_s"].to_numpy() - motion - grip, 0, None)
    w = 0.6
    ax.bar(x, motion, w, color=C1, label="Movimiento", edgecolor="white", linewidth=1)
    ax.bar(x, grip, w, bottom=motion, color=C2, label="Ventosa", edgecolor="white", linewidth=1)
    ax.bar(x, rest, w, bottom=motion + grip, color=NEUTRAL,
           label="Parado (planificación, esperas)", edgecolor="white", linewidth=1)
    for xi, total in zip(x, ct["cycle_time_s"]):
        ax.text(xi, total, f"{total:.1f}", ha="center", va="bottom", color=TEXT, fontsize=8)
    ax.set_xticks(x, [f"{c}\n{d}" for c, d in zip(ct["cycle"], ct["direction"])])
    ax.set(title="Tiempo por ciclo (tiempo de simulación)", ylabel="s")
    ax.grid(axis="x", visible=False)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.22), ncol=3)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def plot_linear_segments(res: ExperimentResults, path: Path) -> None:
    """Desviación máxima respecto a la recta ideal: planificado frente a ejecutado."""
    if "line_dev_exec_max_mm" not in res.phases:
        return
    lin = res.phases[res.phases["kind"] == "linear"].dropna(subset=["line_dev_exec_max_mm"])
    if lin.empty:
        return
    agg = lin.groupby("label", sort=False)[["line_dev_planned_max_mm", "line_dev_exec_max_mm"]].max()
    plt = _plt()
    fig, ax = plt.subplots(figsize=(max(5, 0.9 * len(agg) + 2), 3.8))
    x = np.arange(len(agg))
    w = 0.38
    ax.bar(x - w / 2, agg["line_dev_planned_max_mm"], w - 0.03, color=C1, label="Planificado")
    ax.bar(x + w / 2, agg["line_dev_exec_max_mm"], w - 0.03, color=C2, label="Ejecutado")
    ax.set_xticks(x, agg.index, rotation=30, ha="right")
    ax.set(title="Tramos rectos: desviación máxima a la recta (peor ciclo)", ylabel="mm")
    ax.grid(axis="x", visible=False)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.32), ncol=2)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def plot_tracking(res: ExperimentResults, path: Path) -> None:
    """Error de seguimiento geométrico (ejecutado frente a camino planificado) por fase."""
    ph = res.phases.dropna(subset=["tracking_max_mm"]) if "tracking_max_mm" in res.phases else None
    if ph is None or ph.empty:
        return
    agg = ph.groupby("label", sort=False)["tracking_max_mm"].agg(["mean", "max"])
    plt = _plt()
    fig, ax = plt.subplots(figsize=(max(5, 0.8 * len(agg) + 2), 3.8))
    x = np.arange(len(agg))
    ax.bar(x, agg["max"], 0.6, color=C1)
    ax.scatter(x, agg["mean"], s=36, color=TEXT, zorder=3, label="Media de los ciclos")
    ax.set_xticks(x, agg.index, rotation=30, ha="right")
    ax.set(title="Error de seguimiento geométrico (barra: peor ciclo)", ylabel="mm")
    ax.grid(axis="x", visible=False)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.32), ncol=2)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def plot_durations(res: ExperimentResults, path: Path) -> None:
    """Duración planificada frente a ejecutada (la diagonal es 'igual que lo planificado')."""
    if "planned_duration_s" not in res.phases:
        return
    ph = res.phases.dropna(subset=["planned_duration_s"])
    if ph.empty:
        return
    plt = _plt()
    fig, ax = plt.subplots(figsize=(4.6, 4.2))
    for kind, color, name in (("free", C1, "Libre"), ("linear", C2, "Recto"), ("home", C3, "HOME")):
        sub = ph[ph["kind"] == kind]
        if not sub.empty:
            ax.scatter(sub["planned_duration_s"], sub["exec_duration_s"], s=40, color=color,
                       edgecolor="white", linewidth=1.5, label=name, zorder=3)
    hi = float(np.nanmax(ph[["planned_duration_s", "exec_duration_s"]].to_numpy())) * 1.08
    ax.plot([0, hi], [0, hi], color=NEUTRAL, lw=1, ls="--", zorder=1)
    ax.set(xlim=(0, hi), ylim=(0, hi), xlabel="Planificada [s]", ylabel="Ejecutada [s]",
           title="Duración de cada movimiento")
    ax.legend(loc="upper left")
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def plot_repeatability(res: ExperimentResults, path: Path) -> None:
    """Superpone el mismo tramo libre de los ciclos con el mismo sentido (vista superior)."""
    groups = res.repeatability
    if groups.empty:
        return
    groups = groups[(groups["kind"] == "free") & (groups["n_segments"] >= 2)]
    if groups.empty:
        return
    plt = _plt()
    fig, axes = plt.subplots(1, len(groups), figsize=(4.4 * len(groups), 4.2), squeeze=False)
    for ax, g in zip(axes[0], groups.itertuples()):
        cycles = [int(c) for c in g.cycles.split(",")]
        for i, c in enumerate(cycles):
            ev = res.phases[(res.phases["phase"] == g.phase) & (res.phases["cycle"] == c)]["event"]
            p = res.paths[int(ev.iloc[0])].executed
            ax.plot(p[:, 0], p[:, 1], color=CATEGORICAL[i % len(CATEGORICAL)], lw=1.5,
                    label=f"Ciclo {c}")
        ax.set(title=f"{g.label} {g.direction}\nmáx. {g.dev_max_mm:.1f} mm entre ciclos",
               xlabel="x [m]", ylabel="y [m]")
        ax.set_aspect("equal", adjustable="datalim")
        ax.legend(fontsize=7, loc="upper center", bbox_to_anchor=(0.5, -0.15), ncol=5)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


# ---------------------------------------------------------------------------
# Markdown
# ---------------------------------------------------------------------------

def md_table(df: pd.DataFrame, floatfmt: str = ".2f") -> str:
    if df.empty:
        return "_(sin datos)_\n"

    def fmt(v):
        if isinstance(v, (bool, np.bool_)):
            return "sí" if v else "**NO**"
        if isinstance(v, (float, np.floating)):
            return "—" if not np.isfinite(v) else format(v, floatfmt)
        return str(v).replace("|", "\\|")

    lines = ["| " + " | ".join(map(str, df.columns)) + " |",
             "|" + "|".join("---" for _ in df.columns) + "|"]
    lines += ["| " + " | ".join(fmt(v) for v in r) + " |" for r in df.itertuples(index=False)]
    return "\n".join(lines) + "\n"


def _col(df: pd.DataFrame, cols: dict) -> pd.DataFrame:
    """Selecciona y renombra las columnas que existan."""
    present = {k: v for k, v in cols.items() if k in df.columns}
    return df[list(present)].rename(columns=present)


def write_report(res: ExperimentResults, out_dir: str | Path) -> Path:
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)

    res.phases.to_csv(out / "metrics.csv", index=False)
    res.cycle_times.to_csv(out / "cycles.csv", index=False)
    res.repeatability.to_csv(out / "repeatability.csv", index=False)

    figures = {
        "tcp_paths.png": plot_tcp_paths, "cycle_times.png": plot_cycle_times,
        "durations.png": plot_durations, "tracking.png": plot_tracking,
        "linear_segments.png": plot_linear_segments, "repeatability.png": plot_repeatability,
    }
    made = []
    for name, fn in figures.items():
        fn(res, out / name)
        if (out / name).exists():
            made.append(name)

    ph, ct = res.phases, res.cycle_times
    ok = bool(ph["success"].all())
    off = res.tool_offset * 1e3
    s = [f"# Experimento `{res.name}`\n"]
    s.append(f"- **Planificador:** {', '.join(res.planners)}")
    s.append(f"- **Ciclos:** {res.cycles}  ·  **Fases:** {len(ph)}  ·  "
             f"**Éxito:** {'todas las fases' if ok else '**HAY FASES FALLIDAS**'}")
    s.append(f"- **TCP respecto a tool0 (de /tf_static):** ({off[0]:.1f}, {off[1]:.1f}, {off[2]:.1f}) mm")
    tf = res.tf_check
    if tf["n"]:
        s.append(f"- **Validación FK frente a /tf:** {tf['n']} instantes, error medio "
                 f"{tf['mean_mm']:.3f} mm, máximo {tf['max_mm']:.3f} mm")
    s.append("- Todos los tiempos son de **simulación**, salvo el de planificación (CPU).\n")
    if res.warnings:
        s.append("> **Avisos**")
        s += [f"> - {w}" for w in res.warnings]
        s.append("")

    s.append("## Tiempos por ciclo\n")
    s.append(md_table(_col(ct, {
        "cycle": "Ciclo", "direction": "Sentido", "cycle_time_s": "Ciclo [s]",
        "motion_time_s": "Movimiento [s]", "gripper_time_s": "Ventosa [s]",
        "planning_time_s": "Planificación CPU [s]", "attempts": "Intentos", "success": "Éxito"})))
    if len(ct):
        st = ct["cycle_time_s"]
        s.append(f"Media {st.mean():.2f} s, desviación {st.std(ddof=1) if len(st) > 1 else 0:.2f} s, "
                 f"mín. {st.min():.2f} s, máx. {st.max():.2f} s.\n")
    if "cycle_times.png" in made:
        s.append("![Tiempos por ciclo](cycle_times.png)\n")

    s.append("## Tramos rectos\n")
    s.append("Desviación del TCP respecto a la recta ideal (del inicio al final planificados). "
             "Cartesian fraction 1.00 = MoveIt calculó el tramo completo.\n")
    lin = ph[ph["kind"] == "linear"]
    s.append(md_table(_col(lin, {
        "cycle": "Ciclo", "label": "Fase", "cartesian_fraction": "Fraction",
        "line_dev_planned_max_mm": "Plan. máx [mm]", "line_dev_exec_max_mm": "Ejec. máx [mm]",
        "line_dev_exec_mean_mm": "Ejec. media [mm]", "max_tilt_deg": "Inclinación máx [°]",
        "final_error_mm": "Error final [mm]"})))
    if "linear_segments.png" in made:
        s.append("![Tramos rectos](linear_segments.png)\n")

    s.append("## Seguimiento y duraciones\n")
    s.append("Error de seguimiento **geométrico**: distancia de cada punto ejecutado al camino "
             "planificado. No ve los retrasos (si el robot pasa por el camino exacto pero tarde, "
             "sale 0); por eso se compara también la duración planificada con la ejecutada.\n")
    mov = ph[ph["kind"].isin(["free", "linear", "home"])]
    s.append(md_table(_col(mov, {
        "cycle": "Ciclo", "label": "Fase", "kind": "Tipo", "planning_time_s": "Plan. CPU [s]",
        "attempts": "Intentos", "planned_duration_s": "Dur. plan. [s]",
        "exec_duration_s": "Dur. ejec. [s]", "duration_ratio": "Ejec./plan.",
        "tracking_max_mm": "Seguim. máx [mm]", "exec_length_m": "Long. TCP [m]",
        "exec_joint_length_rad": "Long. art. [rad]", "max_tilt_deg": "Inclin. máx [°]"})))
    for name, title in (("durations.png", "Duraciones"), ("tracking.png", "Seguimiento")):
        if name in made:
            s.append(f"![{title}]({name})\n")

    s.append("## Repetibilidad\n")
    s.append(f"Mismo tramo en ciclos con el mismo sentido. Solo se comparan tramos que empiezan "
             f"y acaban en el mismo sitio (±{5} mm) y miden al menos 1 cm; los demás cuentan "
             f"como excluidos (p. ej. el primer tránsito del ciclo 1 sale de HOME) o sin movimiento "
             f"(el primer tránsito de los ciclos 2, 3... ya empieza encima del punto). La distancia se mide "
             f"tras remuestrear cada camino por longitud de arco.\n")
    s.append(md_table(_col(res.repeatability, {
        "label": "Fase", "direction": "Sentido", "cycles": "Ciclos comparados", "no_motion": "Sin movimiento",
        "n_pairs": "Parejas",
        "pairs_excluded": "Excluidas", "length_mean_m": "Long. media [m]",
        "length_std_m": "Desv. long. [m]", "dev_mean_mm": "Dist. media [mm]",
        "dev_max_mm": "Dist. máx [mm]", "joint_dev_max_rad": "Dif. art. máx [rad]"})))
    if "repeatability.png" in made:
        s.append("![Repetibilidad](repeatability.png)\n")
    if "tcp_paths.png" in made:
        s.append("## Caminos del TCP\n\n![Caminos del TCP](tcp_paths.png)\n")

    s.append("---\nFicheros: `metrics.csv` (una fila por fase), `cycles.csv`, `repeatability.csv`.\n")
    (out / "report.md").write_text("\n".join(s), encoding="utf-8")
    return out / "report.md"
