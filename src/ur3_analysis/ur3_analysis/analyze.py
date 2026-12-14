"""Punto de entrada: analiza un experimento grabado y genera su informe.

    ros2 run ur3_analysis analyze experiments/20261214_133938_wall
    -> reports/20261214_133938_wall/{report.md, metrics.csv, cycles.csv,
                                     repeatability.csv, *.png}

Admite varios experimentos de golpe (un informe por cada uno):
    ros2 run ur3_analysis analyze experiments/*_wall
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from .bag_reader import read_experiment
from .experiment import analyze
from .kinematics import TcpKinematics
from .report import write_report


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Métricas de un experimento de pick & place")
    parser.add_argument("experiments", nargs="+", help="Carpeta(s) del rosbag2 (experiments/...)")
    parser.add_argument("--out", default="reports", help="Carpeta de informes (por defecto: reports)")
    parser.add_argument("--ur-type", default="ur3", help="Modelo UR para la cinemática")
    args = parser.parse_args(argv)

    model = TcpKinematics.from_default_file(args.ur_type).model
    print(f"[analyze] Cinemática: {model.source_file}")
    status = 0
    for exp in args.experiments:
        exp = Path(exp)
        try:
            data = read_experiment(exp)
        except Exception as err:  # noqa: BLE001 - se informa y se sigue con el resto
            print(f"[analyze] ERROR leyendo {exp}: {err}", file=sys.stderr)
            status = 1
            continue
        print(f"[analyze] {data.name}: {len(data.joints.t)} muestras de /joint_states, "
              f"{len(data.events)} eventos, {len(data.tf)} mensajes de /tf")
        res = analyze(data, model)
        report = write_report(res, Path(args.out) / data.name)
        for w in res.warnings:
            print(f"[analyze]   AVISO: {w}")
        ct = res.cycle_times
        if len(ct):
            print(f"[analyze]   {res.cycles} ciclo(s), tiempo medio {ct['cycle_time_s'].mean():.2f} s (sim)")
        if res.tf_check["n"]:
            print(f"[analyze]   FK frente a /tf: máx. {res.tf_check['max_mm']:.3f} mm")
        print(f"[analyze]   Informe: {report}")
    return status


if __name__ == "__main__":
    sys.exit(main())
