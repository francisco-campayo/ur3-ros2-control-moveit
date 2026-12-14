# Evento de una fase del pick & place (lo publica pick_place en /pick_place/events).
# Se graba con rosbag2 y lo usa el análisis de ur3_analysis.

int32 cycle                                # 0 = HOME inicial/final, 1..N = ciclo
string phase                               # nombre legible, p. ej. "PICK (bajada recta)"
string kind                                # free | linear | gripper | home

string planner                             # planificador de los tramos libres

builtin_interfaces/Time start              # inicio de la fase (tiempo de simulación)
builtin_interfaces/Time end                # fin de la fase (tiempo de simulación)

float64 planning_time                      # s de cálculo (reloj de pared), suma de intentos
int32 attempts                             # intentos de planificación usados
float64 cartesian_fraction                 # solo tramos rectos (0..1); -1 si no aplica

bool success
string message                             # motivo del fallo, si lo hay

trajectory_msgs/JointTrajectory planned    # trayectoria planificada (vacía si no hay)
