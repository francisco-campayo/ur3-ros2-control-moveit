# Experimento `20261214_133938_wall`

- **Planificador:** rrtconnect
- **Ciclos:** 3  ·  **Fases:** 38  ·  **Éxito:** todas las fases
- **TCP respecto a tool0 (de /tf_static):** (0.0, 0.0, 117.3) mm
- **Validación FK frente a /tf:** 400 instantes, error medio 0.000 mm, máximo 0.000 mm
- Todos los tiempos son de **simulación**, salvo el de planificación (CPU).

## Tiempos por ciclo

| Ciclo | Sentido | Ciclo [s] | Movimiento [s] | Ventosa [s] | Planificación CPU [s] | Intentos | Éxito |
|---|---|---|---|---|---|---|---|
| 1 | A→B | 19.66 | 19.18 | 0.01 | 0.26 | 10 | sí |
| 2 | B→A | 18.08 | 17.59 | 0.01 | 0.24 | 10 | sí |
| 3 | A→B | 18.13 | 17.61 | 0.01 | 0.26 | 10 | sí |

Media 18.62 s, desviación 0.90 s, mín. 18.08 s, máx. 19.66 s.

![Tiempos por ciclo](cycle_times.png)

## Tramos rectos

Desviación del TCP respecto a la recta ideal (del inicio al final planificados). Cartesian fraction 1.00 = MoveIt calculó el tramo completo.

| Ciclo | Fase | Fraction | Plan. máx [mm] | Ejec. máx [mm] | Ejec. media [mm] | Inclinación máx [°] | Error final [mm] |
|---|---|---|---|---|---|---|---|
| 1 | PRE-PICK ↓ | 1.00 | 0.27 | 0.27 | 0.11 | 0.01 | 0.03 |
| 1 | PICK ↓ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.04 |
| 1 | PRE-PICK ↑ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.04 |
| 1 | T·PICK ↑ | 1.00 | 0.27 | 0.27 | 0.11 | 0.00 | 0.03 |
| 1 | PRE-PLACE ↓ | 1.00 | 0.27 | 0.27 | 0.11 | 0.01 | 0.04 |
| 1 | PLACE ↓ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.04 |
| 1 | PRE-PLACE ↑ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.04 |
| 1 | T·PLACE ↑ | 1.00 | 0.27 | 0.27 | 0.11 | 0.00 | 0.03 |
| 2 | PRE-PICK ↓ | 1.00 | 0.27 | 0.27 | 0.11 | 0.00 | 0.04 |
| 2 | PICK ↓ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.05 |
| 2 | PRE-PICK ↑ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.04 |
| 2 | T·PICK ↑ | 1.00 | 0.27 | 0.27 | 0.11 | 0.00 | 0.03 |
| 2 | PRE-PLACE ↓ | 1.00 | 0.27 | 0.27 | 0.11 | 0.01 | 0.05 |
| 2 | PLACE ↓ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.04 |
| 2 | PRE-PLACE ↑ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.03 |
| 2 | T·PLACE ↑ | 1.00 | 0.27 | 0.27 | 0.11 | 0.00 | 0.04 |
| 3 | PRE-PICK ↓ | 1.00 | 0.27 | 0.27 | 0.11 | 0.00 | 0.04 |
| 3 | PICK ↓ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.03 |
| 3 | PRE-PICK ↑ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.05 |
| 3 | T·PICK ↑ | 1.00 | 0.27 | 0.27 | 0.11 | 0.00 | 0.03 |
| 3 | PRE-PLACE ↓ | 1.00 | 0.27 | 0.27 | 0.11 | 0.00 | 0.04 |
| 3 | PLACE ↓ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.03 |
| 3 | PRE-PLACE ↑ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.05 |
| 3 | T·PLACE ↑ | 1.00 | 0.27 | 0.27 | 0.11 | 0.00 | 0.03 |

![Tramos rectos](linear_segments.png)

## Seguimiento y duraciones

Error de seguimiento **geométrico**: distancia de cada punto ejecutado al camino planificado. No ve los retrasos (si el robot pasa por el camino exacto pero tarde, sale 0); por eso se compara también la duración planificada con la ejecutada.

| Ciclo | Fase | Tipo | Plan. CPU [s] | Intentos | Dur. plan. [s] | Dur. ejec. [s] | Ejec./plan. | Seguim. máx [mm] | Long. TCP [m] | Long. art. [rad] | Inclin. máx [°] |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | HOME inicial | home | 0.18 | 1 | 1.61 | 1.62 | 1.00 | 0.00 | 0.67 | 3.54 | 90.00 |
| 1 | T·PICK (libre) | free | 0.10 | 1 | 1.51 | 1.57 | 1.04 | 0.15 | 0.11 | 2.45 | 0.08 |
| 1 | PRE-PICK ↓ | linear | 0.01 | 1 | 2.15 | 2.19 | 1.02 | 0.03 | 0.10 | 0.99 | 0.01 |
| 1 | PICK ↓ | linear | 0.00 | 1 | 1.93 | 1.93 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 1 | PRE-PICK ↑ | linear | 0.01 | 1 | 1.93 | 1.93 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 1 | T·PICK ↑ | linear | 0.01 | 1 | 2.15 | 2.16 | 1.00 | 0.01 | 0.10 | 0.99 | 0.00 |
| 1 | T·PLACE (libre+pieza) | free | 0.13 | 1 | 1.20 | 1.22 | 1.01 | 0.00 | 0.31 | 1.85 | 0.01 |
| 1 | PRE-PLACE ↓ | linear | 0.00 | 1 | 2.15 | 2.16 | 1.00 | 0.01 | 0.10 | 0.99 | 0.01 |
| 1 | PLACE ↓ | linear | 0.00 | 1 | 1.93 | 1.93 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 1 | PRE-PLACE ↑ | linear | 0.01 | 1 | 1.93 | 1.94 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 1 | T·PLACE ↑ | linear | 0.00 | 1 | 2.15 | 2.15 | 1.00 | 0.01 | 0.10 | 0.99 | 0.00 |
| 2 | T·PICK (libre) | free | 0.08 | 1 | — | 0.00 | — | — | — | — | — |
| 2 | PRE-PICK ↓ | linear | 0.00 | 1 | 2.15 | 2.16 | 1.00 | 0.01 | 0.10 | 0.99 | 0.00 |
| 2 | PICK ↓ | linear | 0.00 | 1 | 1.93 | 1.93 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 2 | PRE-PICK ↑ | linear | 0.00 | 1 | 1.93 | 1.94 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 2 | T·PICK ↑ | linear | 0.00 | 1 | 2.15 | 2.15 | 1.00 | 0.01 | 0.10 | 0.99 | 0.00 |
| 2 | T·PLACE (libre+pieza) | free | 0.13 | 1 | 1.20 | 1.21 | 1.01 | 0.01 | 0.31 | 1.85 | 0.01 |
| 2 | PRE-PLACE ↓ | linear | 0.00 | 1 | 2.15 | 2.19 | 1.02 | 0.15 | 0.10 | 0.99 | 0.01 |
| 2 | PLACE ↓ | linear | 0.00 | 1 | 1.93 | 1.93 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 2 | PRE-PLACE ↑ | linear | 0.00 | 1 | 1.93 | 1.94 | 1.01 | 0.01 | 0.10 | 0.96 | 0.00 |
| 2 | T·PLACE ↑ | linear | 0.00 | 1 | 2.15 | 2.15 | 1.00 | 0.01 | 0.10 | 0.99 | 0.00 |
| 3 | T·PICK (libre) | free | 0.09 | 1 | — | 0.00 | — | — | — | — | — |
| 3 | PRE-PICK ↓ | linear | 0.00 | 1 | 2.15 | 2.16 | 1.00 | 0.01 | 0.10 | 0.99 | 0.00 |
| 3 | PICK ↓ | linear | 0.01 | 1 | 1.93 | 1.93 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 3 | PRE-PICK ↑ | linear | 0.01 | 1 | 1.93 | 1.93 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 3 | T·PICK ↑ | linear | 0.00 | 1 | 2.15 | 2.16 | 1.00 | 0.01 | 0.10 | 0.99 | 0.00 |
| 3 | T·PLACE (libre+pieza) | free | 0.13 | 1 | 1.20 | 1.21 | 1.01 | 0.00 | 0.31 | 1.85 | 0.00 |
| 3 | PRE-PLACE ↓ | linear | 0.00 | 1 | 2.15 | 2.19 | 1.02 | 0.10 | 0.10 | 0.99 | 0.00 |
| 3 | PLACE ↓ | linear | 0.00 | 1 | 1.93 | 1.93 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 3 | PRE-PLACE ↑ | linear | 0.00 | 1 | 1.93 | 1.93 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 3 | T·PLACE ↑ | linear | 0.00 | 1 | 2.15 | 2.16 | 1.00 | 0.01 | 0.10 | 0.99 | 0.00 |
| 0 | HOME final | home | 0.16 | 1 | 1.93 | 1.94 | 1.00 | 0.01 | 0.41 | 4.30 | 0.07 |

![Duraciones](durations.png)

![Seguimiento](tracking.png)

## Repetibilidad

Mismo tramo en ciclos con el mismo sentido. Solo se comparan tramos que empiezan y acaban en el mismo sitio (±5 mm) y miden al menos 1 cm; los demás cuentan como excluidos (p. ej. el primer tránsito del ciclo 1 sale de HOME) o sin movimiento (el primer tránsito de los ciclos 2, 3... ya empieza encima del punto). La distancia se mide tras remuestrear cada camino por longitud de arco.

| Fase | Sentido | Ciclos comparados | Sin movimiento | Parejas | Excluidas | Long. media [m] | Desv. long. [m] | Dist. media [mm] | Dist. máx [mm] | Dif. art. máx [rad] |
|---|---|---|---|---|---|---|---|---|---|---|
| T·PICK (libre) | A→B | 1 | 1 | 0 | 0 | 0.11 | — | — | — | — |
| PRE-PICK ↓ | A→B | 1,3 | 0 | 1 | 0 | 0.10 | 0.00 | 0.01 | 0.02 | 0.00 |
| PICK ↓ | A→B | 1,3 | 0 | 1 | 0 | 0.10 | 0.00 | 0.01 | 0.01 | 0.00 |
| PRE-PICK ↑ | A→B | 1,3 | 0 | 1 | 0 | 0.10 | 0.00 | 0.01 | 0.01 | 0.00 |
| T·PICK ↑ | A→B | 1,3 | 0 | 1 | 0 | 0.10 | 0.00 | 0.01 | 0.01 | 0.00 |
| T·PLACE (libre+pieza) | A→B | 1,3 | 0 | 1 | 0 | 0.31 | 0.00 | 0.06 | 0.12 | 0.00 |
| PRE-PLACE ↓ | A→B | 1,3 | 0 | 1 | 0 | 0.10 | 0.00 | 0.06 | 0.12 | 0.00 |
| PLACE ↓ | A→B | 1,3 | 0 | 1 | 0 | 0.10 | 0.00 | 0.00 | 0.00 | 0.00 |
| PRE-PLACE ↑ | A→B | 1,3 | 0 | 1 | 0 | 0.10 | 0.00 | 0.01 | 0.01 | 0.00 |
| T·PLACE ↑ | A→B | 1,3 | 0 | 1 | 0 | 0.10 | 0.00 | 0.01 | 0.01 | 0.00 |
| T·PICK (libre) | B→A |  | 1 | 0 | 0 | — | — | — | — | — |
| PRE-PICK ↓ | B→A | 2 | 0 | 0 | 0 | 0.10 | — | — | — | — |
| PICK ↓ | B→A | 2 | 0 | 0 | 0 | 0.10 | — | — | — | — |
| PRE-PICK ↑ | B→A | 2 | 0 | 0 | 0 | 0.10 | — | — | — | — |
| T·PICK ↑ | B→A | 2 | 0 | 0 | 0 | 0.10 | — | — | — | — |
| T·PLACE (libre+pieza) | B→A | 2 | 0 | 0 | 0 | 0.31 | — | — | — | — |
| PRE-PLACE ↓ | B→A | 2 | 0 | 0 | 0 | 0.10 | — | — | — | — |
| PLACE ↓ | B→A | 2 | 0 | 0 | 0 | 0.10 | — | — | — | — |
| PRE-PLACE ↑ | B→A | 2 | 0 | 0 | 0 | 0.10 | — | — | — | — |
| T·PLACE ↑ | B→A | 2 | 0 | 0 | 0 | 0.10 | — | — | — | — |

![Repetibilidad](repeatability.png)

## Caminos del TCP

![Caminos del TCP](tcp_paths.png)

---
Ficheros: `metrics.csv` (una fila por fase), `cycles.csv`, `repeatability.csv`.
