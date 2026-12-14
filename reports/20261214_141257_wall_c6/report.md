# Experimento `20261214_141257_wall_c6`

- **Planificador:** rrtconnect
- **Ciclos:** 6  ·  **Fases:** 74  ·  **Éxito:** todas las fases
- **TCP respecto a tool0 (de /tf_static):** (0.0, 0.0, 117.3) mm
- **Validación FK frente a /tf:** 400 instantes, error medio 0.000 mm, máximo 0.000 mm
- Todos los tiempos son de **simulación**, salvo el de planificación (CPU).

## Tiempos por ciclo

| Ciclo | Sentido | Ciclo [s] | Movimiento [s] | Ventosa [s] | Planificación CPU [s] | Intentos | Éxito |
|---|---|---|---|---|---|---|---|
| 1 | A→B | 19.62 | 19.20 | 0.01 | 0.27 | 10 | sí |
| 2 | B→A | 18.08 | 17.57 | 0.01 | 0.23 | 10 | sí |
| 3 | A→B | 18.14 | 17.67 | 0.01 | 0.41 | 10 | sí |
| 4 | B→A | 18.07 | 17.62 | 0.01 | 0.23 | 10 | sí |
| 5 | A→B | 18.13 | 17.58 | 0.01 | 0.26 | 10 | sí |
| 6 | B→A | 18.11 | 17.65 | 0.01 | 0.34 | 10 | sí |

Media 18.36 s, desviación 0.62 s, mín. 18.07 s, máx. 19.62 s.

![Tiempos por ciclo](cycle_times.png)

## Tramos rectos

Desviación del TCP respecto a la recta ideal (del inicio al final planificados). Cartesian fraction 1.00 = MoveIt calculó el tramo completo.

| Ciclo | Fase | Fraction | Plan. máx [mm] | Ejec. máx [mm] | Ejec. media [mm] | Inclinación máx [°] | Error final [mm] |
|---|---|---|---|---|---|---|---|
| 1 | PRE-PICK ↓ | 1.00 | 0.27 | 0.27 | 0.11 | 0.01 | 0.05 |
| 1 | PICK ↓ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.03 |
| 1 | PRE-PICK ↑ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.03 |
| 1 | T·PICK ↑ | 1.00 | 0.27 | 0.27 | 0.11 | 0.00 | 0.03 |
| 1 | PRE-PLACE ↓ | 1.00 | 0.27 | 0.27 | 0.11 | 0.01 | 0.04 |
| 1 | PLACE ↓ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.05 |
| 1 | PRE-PLACE ↑ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.04 |
| 1 | T·PLACE ↑ | 1.00 | 0.27 | 0.27 | 0.11 | 0.00 | 0.04 |
| 2 | PRE-PICK ↓ | 1.00 | 0.27 | 0.27 | 0.11 | 0.00 | 0.05 |
| 2 | PICK ↓ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.05 |
| 2 | PRE-PICK ↑ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.05 |
| 2 | T·PICK ↑ | 1.00 | 0.27 | 0.27 | 0.11 | 0.00 | 0.03 |
| 2 | PRE-PLACE ↓ | 1.00 | 0.27 | 0.27 | 0.11 | 0.00 | 0.04 |
| 2 | PLACE ↓ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.04 |
| 2 | PRE-PLACE ↑ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.05 |
| 2 | T·PLACE ↑ | 1.00 | 0.27 | 0.27 | 0.11 | 0.00 | 0.03 |
| 3 | PRE-PICK ↓ | 1.00 | 0.27 | 0.27 | 0.11 | 0.00 | 0.04 |
| 3 | PICK ↓ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.05 |
| 3 | PRE-PICK ↑ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.05 |
| 3 | T·PICK ↑ | 1.00 | 0.27 | 0.27 | 0.11 | 0.00 | 0.04 |
| 3 | PRE-PLACE ↓ | 1.00 | 0.27 | 0.27 | 0.11 | 0.01 | 0.04 |
| 3 | PLACE ↓ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.04 |
| 3 | PRE-PLACE ↑ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.04 |
| 3 | T·PLACE ↑ | 1.00 | 0.27 | 0.27 | 0.11 | 0.00 | 0.04 |
| 4 | PRE-PICK ↓ | 1.00 | 0.27 | 0.27 | 0.11 | 0.00 | 0.04 |
| 4 | PICK ↓ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.03 |
| 4 | PRE-PICK ↑ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.04 |
| 4 | T·PICK ↑ | 1.00 | 0.27 | 0.27 | 0.11 | 0.00 | 0.04 |
| 4 | PRE-PLACE ↓ | 1.00 | 0.27 | 0.27 | 0.11 | 0.00 | 0.04 |
| 4 | PLACE ↓ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.03 |
| 4 | PRE-PLACE ↑ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.05 |
| 4 | T·PLACE ↑ | 1.00 | 0.27 | 0.27 | 0.11 | 0.00 | 0.04 |
| 5 | PRE-PICK ↓ | 1.00 | 0.27 | 0.27 | 0.11 | 0.00 | 0.04 |
| 5 | PICK ↓ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.03 |
| 5 | PRE-PICK ↑ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.05 |
| 5 | T·PICK ↑ | 1.00 | 0.27 | 0.27 | 0.11 | 0.00 | 0.03 |
| 5 | PRE-PLACE ↓ | 1.00 | 0.27 | 0.27 | 0.11 | 0.00 | 0.04 |
| 5 | PLACE ↓ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.04 |
| 5 | PRE-PLACE ↑ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.05 |
| 5 | T·PLACE ↑ | 1.00 | 0.27 | 0.27 | 0.11 | 0.00 | 0.03 |
| 6 | PRE-PICK ↓ | 1.00 | 0.27 | 0.27 | 0.11 | 0.00 | 0.04 |
| 6 | PICK ↓ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.04 |
| 6 | PRE-PICK ↑ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.05 |
| 6 | T·PICK ↑ | 1.00 | 0.27 | 0.27 | 0.11 | 0.00 | 0.04 |
| 6 | PRE-PLACE ↓ | 1.00 | 0.27 | 0.27 | 0.11 | 0.01 | 0.05 |
| 6 | PLACE ↓ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.04 |
| 6 | PRE-PLACE ↑ | 1.00 | 0.28 | 0.28 | 0.10 | 0.00 | 0.04 |
| 6 | T·PLACE ↑ | 1.00 | 0.27 | 0.27 | 0.11 | 0.00 | 0.03 |

![Tramos rectos](linear_segments.png)

## Seguimiento y duraciones

Error de seguimiento **geométrico**: distancia de cada punto ejecutado al camino planificado. No ve los retrasos (si el robot pasa por el camino exacto pero tarde, sale 0); por eso se compara también la duración planificada con la ejecutada.

| Ciclo | Fase | Tipo | Plan. CPU [s] | Intentos | Dur. plan. [s] | Dur. ejec. [s] | Ejec./plan. | Seguim. máx [mm] | Long. TCP [m] | Long. art. [rad] | Inclin. máx [°] |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | HOME inicial | home | 0.22 | 1 | 1.61 | 1.61 | 1.00 | 0.00 | 0.67 | 3.54 | 90.00 |
| 1 | T·PICK (libre) | free | 0.11 | 1 | 1.51 | 1.57 | 1.04 | 0.22 | 0.11 | 2.45 | 0.08 |
| 1 | PRE-PICK ↓ | linear | 0.00 | 1 | 2.15 | 2.19 | 1.02 | 0.04 | 0.10 | 0.99 | 0.01 |
| 1 | PICK ↓ | linear | 0.01 | 1 | 1.93 | 1.93 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 1 | PRE-PICK ↑ | linear | 0.00 | 1 | 1.93 | 1.94 | 1.01 | 0.01 | 0.10 | 0.96 | 0.00 |
| 1 | T·PICK ↑ | linear | 0.00 | 1 | 2.15 | 2.16 | 1.00 | 0.01 | 0.10 | 0.99 | 0.00 |
| 1 | T·PLACE (libre+pieza) | free | 0.12 | 1 | 1.20 | 1.24 | 1.03 | 0.01 | 0.31 | 1.85 | 0.01 |
| 1 | PRE-PLACE ↓ | linear | 0.00 | 1 | 2.15 | 2.16 | 1.00 | 0.01 | 0.10 | 0.99 | 0.01 |
| 1 | PLACE ↓ | linear | 0.00 | 1 | 1.93 | 1.93 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 1 | PRE-PLACE ↑ | linear | 0.00 | 1 | 1.93 | 1.94 | 1.01 | 0.01 | 0.10 | 0.96 | 0.00 |
| 1 | T·PLACE ↑ | linear | 0.00 | 1 | 2.15 | 2.15 | 1.00 | 0.01 | 0.10 | 0.99 | 0.00 |
| 2 | T·PICK (libre) | free | 0.07 | 1 | — | 0.00 | — | — | — | — | — |
| 2 | PRE-PICK ↓ | linear | 0.00 | 1 | 2.15 | 2.15 | 1.00 | 0.01 | 0.10 | 0.99 | 0.00 |
| 2 | PICK ↓ | linear | 0.00 | 1 | 1.93 | 1.92 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 2 | PRE-PICK ↑ | linear | 0.00 | 1 | 1.93 | 1.93 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 2 | T·PICK ↑ | linear | 0.00 | 1 | 2.15 | 2.16 | 1.00 | 0.01 | 0.10 | 0.99 | 0.00 |
| 2 | T·PLACE (libre+pieza) | free | 0.13 | 1 | 1.20 | 1.21 | 1.01 | 0.00 | 0.31 | 1.85 | 0.00 |
| 2 | PRE-PLACE ↓ | linear | 0.00 | 1 | 2.15 | 2.17 | 1.01 | 0.04 | 0.10 | 0.99 | 0.00 |
| 2 | PLACE ↓ | linear | 0.01 | 1 | 1.93 | 1.93 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 2 | PRE-PLACE ↑ | linear | 0.00 | 1 | 1.93 | 1.93 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 2 | T·PLACE ↑ | linear | 0.00 | 1 | 2.15 | 2.16 | 1.00 | 0.01 | 0.10 | 0.99 | 0.00 |
| 3 | T·PICK (libre) | free | 0.07 | 1 | — | 0.00 | — | — | — | — | — |
| 3 | PRE-PICK ↓ | linear | 0.00 | 1 | 2.15 | 2.16 | 1.00 | 0.01 | 0.10 | 0.99 | 0.00 |
| 3 | PICK ↓ | linear | 0.00 | 1 | 1.93 | 1.93 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 3 | PRE-PICK ↑ | linear | 0.00 | 1 | 1.93 | 1.93 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 3 | T·PICK ↑ | linear | 0.00 | 1 | 2.15 | 2.15 | 1.00 | 0.01 | 0.10 | 0.99 | 0.00 |
| 3 | T·PLACE (libre+pieza) | free | 0.31 | 1 | 1.20 | 1.32 | 1.10 | 0.02 | 0.31 | 1.85 | 0.01 |
| 3 | PRE-PLACE ↓ | linear | 0.00 | 1 | 2.15 | 2.16 | 1.00 | 0.01 | 0.10 | 0.99 | 0.01 |
| 3 | PLACE ↓ | linear | 0.00 | 1 | 1.93 | 1.93 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 3 | PRE-PLACE ↑ | linear | 0.01 | 1 | 1.93 | 1.94 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 3 | T·PLACE ↑ | linear | 0.00 | 1 | 2.15 | 2.15 | 1.00 | 0.01 | 0.10 | 0.99 | 0.00 |
| 4 | T·PICK (libre) | free | 0.06 | 1 | — | 0.00 | — | — | — | — | — |
| 4 | PRE-PICK ↓ | linear | 0.00 | 1 | 2.15 | 2.16 | 1.00 | 0.01 | 0.10 | 0.99 | 0.00 |
| 4 | PICK ↓ | linear | 0.00 | 1 | 1.93 | 1.93 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 4 | PRE-PICK ↑ | linear | 0.00 | 1 | 1.93 | 1.93 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 4 | T·PICK ↑ | linear | 0.00 | 1 | 2.15 | 2.15 | 1.00 | 0.01 | 0.10 | 0.99 | 0.00 |
| 4 | T·PLACE (libre+pieza) | free | 0.14 | 1 | 1.20 | 1.25 | 1.04 | 0.02 | 0.31 | 1.85 | 0.00 |
| 4 | PRE-PLACE ↓ | linear | 0.00 | 1 | 2.15 | 2.19 | 1.02 | 0.22 | 0.10 | 0.99 | 0.00 |
| 4 | PLACE ↓ | linear | 0.00 | 1 | 1.93 | 1.93 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 4 | PRE-PLACE ↑ | linear | 0.00 | 1 | 1.93 | 1.93 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 4 | T·PLACE ↑ | linear | 0.00 | 1 | 2.15 | 2.15 | 1.00 | 0.01 | 0.10 | 0.99 | 0.00 |
| 5 | T·PICK (libre) | free | 0.07 | 1 | — | 0.00 | — | — | — | — | — |
| 5 | PRE-PICK ↓ | linear | 0.00 | 1 | 2.15 | 2.16 | 1.00 | 0.01 | 0.10 | 0.99 | 0.00 |
| 5 | PICK ↓ | linear | 0.00 | 1 | 1.93 | 1.93 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 5 | PRE-PICK ↑ | linear | 0.00 | 1 | 1.93 | 1.93 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 5 | T·PICK ↑ | linear | 0.00 | 1 | 2.15 | 2.15 | 1.00 | 0.01 | 0.10 | 0.99 | 0.00 |
| 5 | T·PLACE (libre+pieza) | free | 0.16 | 1 | 1.20 | 1.22 | 1.02 | 0.01 | 0.31 | 1.85 | 0.00 |
| 5 | PRE-PLACE ↓ | linear | 0.00 | 1 | 2.15 | 2.16 | 1.00 | 0.01 | 0.10 | 0.99 | 0.00 |
| 5 | PLACE ↓ | linear | 0.00 | 1 | 1.93 | 1.93 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 5 | PRE-PLACE ↑ | linear | 0.00 | 1 | 1.93 | 1.93 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 5 | T·PLACE ↑ | linear | 0.00 | 1 | 2.15 | 2.16 | 1.00 | 0.01 | 0.10 | 0.99 | 0.00 |
| 6 | T·PICK (libre) | free | 0.09 | 1 | — | 0.00 | — | — | — | — | — |
| 6 | PRE-PICK ↓ | linear | 0.00 | 1 | 2.15 | 2.16 | 1.00 | 0.01 | 0.10 | 0.99 | 0.00 |
| 6 | PICK ↓ | linear | 0.00 | 1 | 1.93 | 1.93 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 6 | PRE-PICK ↑ | linear | 0.00 | 1 | 1.93 | 1.94 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 6 | T·PICK ↑ | linear | 0.00 | 1 | 2.15 | 2.15 | 1.00 | 0.01 | 0.10 | 0.99 | 0.00 |
| 6 | T·PLACE (libre+pieza) | free | 0.22 | 1 | 1.20 | 1.29 | 1.07 | 0.02 | 0.31 | 1.85 | 0.01 |
| 6 | PRE-PLACE ↓ | linear | 0.00 | 1 | 2.15 | 2.18 | 1.01 | 0.10 | 0.10 | 0.99 | 0.01 |
| 6 | PLACE ↓ | linear | 0.00 | 1 | 1.93 | 1.92 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 6 | PRE-PLACE ↑ | linear | 0.01 | 1 | 1.93 | 1.93 | 1.00 | 0.01 | 0.10 | 0.96 | 0.00 |
| 6 | T·PLACE ↑ | linear | 0.00 | 1 | 2.15 | 2.15 | 1.00 | 0.01 | 0.10 | 0.99 | 0.00 |
| 0 | HOME final | home | 0.34 | 1 | 1.51 | 1.59 | 1.06 | 0.02 | 0.11 | 2.45 | 0.06 |

![Duraciones](durations.png)

![Seguimiento](tracking.png)

## Repetibilidad

Mismo tramo en ciclos con el mismo sentido. Solo se comparan tramos que empiezan y acaban en el mismo sitio (±5 mm) y miden al menos 1 cm; los demás cuentan como excluidos (p. ej. el primer tránsito del ciclo 1 sale de HOME) o sin movimiento (el primer tránsito de los ciclos 2, 3... ya empieza encima del punto). La distancia se mide tras remuestrear cada camino por longitud de arco.

| Fase | Sentido | Ciclos comparados | Sin movimiento | Parejas | Excluidas | Long. media [m] | Desv. long. [m] | Dist. media [mm] | Dist. máx [mm] | Dif. art. máx [rad] |
|---|---|---|---|---|---|---|---|---|---|---|
| T·PICK (libre) | A→B | 1 | 2 | 0 | 0 | 0.11 | — | — | — | — |
| PRE-PICK ↓ | A→B | 1,3,5 | 0 | 3 | 0 | 0.10 | 0.00 | 0.05 | 0.12 | 0.00 |
| PICK ↓ | A→B | 1,3,5 | 0 | 3 | 0 | 0.10 | 0.00 | 0.01 | 0.02 | 0.00 |
| PRE-PICK ↑ | A→B | 1,3,5 | 0 | 3 | 0 | 0.10 | 0.00 | 0.01 | 0.02 | 0.00 |
| T·PICK ↑ | A→B | 1,3,5 | 0 | 3 | 0 | 0.10 | 0.00 | 0.01 | 0.01 | 0.00 |
| T·PLACE (libre+pieza) | A→B | 1,3,5 | 0 | 3 | 0 | 0.31 | 0.00 | 0.04 | 0.07 | 0.00 |
| PRE-PLACE ↓ | A→B | 1,3,5 | 0 | 3 | 0 | 0.10 | 0.00 | 0.03 | 0.07 | 0.00 |
| PLACE ↓ | A→B | 1,3,5 | 0 | 3 | 0 | 0.10 | 0.00 | 0.00 | 0.01 | 0.00 |
| PRE-PLACE ↑ | A→B | 1,3,5 | 0 | 3 | 0 | 0.10 | 0.00 | 0.01 | 0.01 | 0.00 |
| T·PLACE ↑ | A→B | 1,3,5 | 0 | 3 | 0 | 0.10 | 0.00 | 0.00 | 0.01 | 0.00 |
| T·PICK (libre) | B→A |  | 3 | 0 | 0 | — | — | — | — | — |
| PRE-PICK ↓ | B→A | 2,4,6 | 0 | 3 | 0 | 0.10 | 0.00 | 0.00 | 0.01 | 0.00 |
| PICK ↓ | B→A | 2,4,6 | 0 | 3 | 0 | 0.10 | 0.00 | 0.01 | 0.02 | 0.00 |
| PRE-PICK ↑ | B→A | 2,4,6 | 0 | 3 | 0 | 0.10 | 0.00 | 0.01 | 0.02 | 0.00 |
| T·PICK ↑ | B→A | 2,4,6 | 0 | 3 | 0 | 0.10 | 0.00 | 0.00 | 0.01 | 0.00 |
| T·PLACE (libre+pieza) | B→A | 2,4,6 | 0 | 3 | 0 | 0.31 | 0.00 | 0.05 | 0.11 | 0.00 |
| PRE-PLACE ↓ | B→A | 2,4,6 | 0 | 3 | 0 | 0.10 | 0.00 | 0.10 | 0.28 | 0.00 |
| PLACE ↓ | B→A | 2,4,6 | 0 | 3 | 0 | 0.10 | 0.00 | 0.01 | 0.02 | 0.00 |
| PRE-PLACE ↑ | B→A | 2,4,6 | 0 | 3 | 0 | 0.10 | 0.00 | 0.01 | 0.01 | 0.00 |
| T·PLACE ↑ | B→A | 2,4,6 | 0 | 3 | 0 | 0.10 | 0.00 | 0.01 | 0.01 | 0.00 |

![Repetibilidad](repeatability.png)

## Caminos del TCP

![Caminos del TCP](tcp_paths.png)

---
Ficheros: `metrics.csv` (una fila por fase), `cycles.csv`, `repeatability.csv`.
