# UR3 – Control cinemático y planificación con ROS 2 Jazzy

Proyecto personal de robótica sobre un **Universal Robots UR3** simulado en **Gazebo Harmonic**. Va desde el control articular de bajo nivel, con perfiles de trayectoria y un lazo de control propios, hasta la planificación con evasión de obstáculos en **MoveIt 2**.

![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-orange)
![C++](https://img.shields.io/badge/C++-17-00599C?logo=cplusplus)
![Python](https://img.shields.io/badge/Python-3.12-3776AB?logo=python)

<!-- TODO: añadir un GIF del robot rodeando el pilar, p. ej. media/fase2_pilar.gif
     (ojo: la carpeta docs/ está en .gitignore, por eso se usa media/) -->

---

## Contenido

- [Resumen](#resumen)
- [Estructura del repositorio](#estructura-del-repositorio)
- [Dependencias de terceros (Universal Robots)](#dependencias-de-terceros-universal-robots)
- [Guía de instalación paso a paso](#guía-de-instalación-paso-a-paso)
- [Uso](#uso)
- [Tests](#tests)
- [Problemas resueltos](#problemas-resueltos)
- [Hoja de ruta](#hoja-de-ruta)

---

## Resumen

| Fase | Contenido | Lenguaje | Estado |
|---|---|---|---|
| **1. Control cinemático** | Interpolación cúbica/quíntica, lazo *feedforward* + proporcional sobre `forward_velocity_controller`, servicio *Go Home* con perfil trapezoidal sincronizado | Python | ✅ Completada |
| **Herramientas de análisis** | Cinemática directa y jacobiano geométrico propios, a partir de la calibración del fabricante; detección de singularidades por SVD | Python | ✅ Completada |
| **2. Planificación con MoveIt 2** | `MoveGroupInterface` multihilo, obstáculo de colisión añadido en tiempo de ejecución, objetivo cartesiano XYZ con orientación libre | C++ | ✅ Completada |
| **Herramientas intercambiables** | Robot genérico + herramientas como macros xacro seleccionables (`tool:=none\|epick`); ventosa Robotiq EPick con TCP propio | xacro | ✅ Completada |
| **3A. Trayectorias cartesianas** | *Pick & place* con aproximación y retirada lineales (`computeCartesianPath`) y transporte con OMPL | C++ | 🚧 En curso |
| **3B. Visión** | Cámara simulada en el efector final para *visual servoing* | C++/Python | 📋 Pendiente |

---

## Estructura del repositorio

El repositorio es la raíz de un **workspace de colcon**. Solo contiene los paquetes propios; los del fabricante se instalan como binarios (ver la sección siguiente).

```
ur3-ros2-control-moveit/
├── LICENSE                         # MIT
├── .gitignore                      # Excluye build/, install/ y log/
└── src/
    ├── my_ur_control/              # ament_python – Fase 1 y herramientas de análisis
    │   ├── my_ur_control/
    │   │   ├── custom_controller.py    # Lazo FF + Kp sobre forward_velocity_controller
    │   │   ├── interpolators.py        # Interpoladores cúbico y quíntico
    │   │   ├── go_home_service.py      # Servicio /go_home (std_srvs/SetBool)
    │   │   ├── trajectory_utils.py     # Perfil trapezoidal multi-articulación sincronizado
    │   │   ├── ur_kinematics.py        # FK + jacobiano desde default_kinematics.yaml (sin ROS)
    │   │   ├── singularity_utils.py    # Límites articulares y detección de singularidades (SVD)
    │   │   └── simple_trajectory.py    # Envío básico de JointTrajectory
    │   └── test/                       # pytest + launch_testing
    │
    ├── ur3_cell_interfaces/        # Mensajes propios (PhaseEvent: eventos del pick & place)
    │
    ├── ur3_analysis/               # ament_python – Métricas de experimentos (Fase 3A.3)
    │   ├── ur3_analysis/
    │   │   ├── bag_reader.py           # rosbag2 (MCAP) → numpy (lo único que depende de ROS)
    │   │   ├── kinematics.py           # TCP = FK de my_ur_control ∘ tool0→tcp de /tf_static
    │   │   ├── metrics.py              # Métricas puras con numpy
    │   │   ├── experiment.py           # Métricas por fase, por ciclo, repetibilidad, FK vs /tf
    │   │   ├── report.py               # report.md + CSV + gráficas PNG
    │   │   └── analyze.py              # ros2 run ur3_analysis analyze <experimento>
    │   ├── notebooks/analysis.ipynb    # El mismo análisis, paso a paso
    │   └── test/                       # Tests con experimentos sintéticos
    │
    │
    ├── ur3_cell_description/       # ament_cmake – Modelo de la celda (robot + herramientas)
    │   ├── urdf/
    │   │   ├── ur3_cell.urdf.xacro     # UR3 genérico (ur_description) + suelo + herramienta
    │   │   └── tools/
    │   │       ├── tools.xacro         # Selector de herramientas (tool:=...)
    │   │       ├── tool_none.xacro     # Sin herramienta: tcp = tool0
    │   │       └── tool_epick.xacro    # Ventosa Robotiq EPick
    │   ├── srdf/ur3_cell.srdf.xacro    # Grupo base_link → tcp + colisiones por herramienta
    │   ├── scenes/                     # Escenas: none, wall, pillar (obstáculos + caja)
    │   └── third_party/robotiq_epick/  # Malla de la EPick (BSD-3, ver su README)
    │
    └── ur_moveit_cpp/              # ament_cmake – Fase 2 en adelante
        ├── include/ur_moveit_cpp/
        │   └── robot_model_utils.hpp   # Modelo del robot tomado de move_group + info del TCP
        ├── src/move_arm.cpp            # Planificación con evasión de obstáculos (Fase 2)
        ├── src/scene_loader.cpp        # Carga una escena en MoveIt (/apply_planning_scene)
        ├── src/vacuum_gripper.cpp      # Ventosa simulada (DetachableJoint de Gazebo)
        ├── src/pick_place.cpp          # Pick & place: tramos libres + rectos, ventosa, N ciclos
        └── launch/
            ├── ur3_sim_moveit.launch.py    # Arranque completo: Gazebo + MoveIt + RViz
            ├── rviz_moveit.launch.py       # RViz con MoveIt
            ├── run_move_arm.launch.py      # Nodo de la Fase 2
            ├── run_pick_place.launch.py    # Pick & place (cycles:=N)
            └── ur3_cell_config.py          # Configuración de MoveIt común a los launch
```

---

## Dependencias de terceros (Universal Robots)

Este proyecto se apoya en los paquetes oficiales de **Universal Robots**, que contienen el modelo del robot (cinemática, límites, mallas), la simulación en Gazebo y la configuración de MoveIt. Son propiedad de su autor y tienen su propia licencia, así que **no se incluyen en este repositorio** y **no se modifican**: se instalan como paquetes binarios de ROS 2 Jazzy, tal como los publica el fabricante.

| Paquete | Para qué se usa |
|---|---|
| `ur_description` ([repo](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description)) | URDF/Xacro, `default_kinematics.yaml` y `joint_limits.yaml` del UR3 |
| `ur_simulation_gz` ([repo](https://github.com/UniversalRobots/Universal_Robots_ROS2_GZ_Simulation)) | UR3 en Gazebo Harmonic con ros2_control |
| `ur_moveit_config` ([repo](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver)) | SRDF, cinemática y límites para MoveIt 2 |
| `ur_robot_driver` ([repo](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver)) | Lo necesita el launch de `ur_moveit_config` |

Además, de la ventosa **Robotiq EPick** solo se incluye su malla visual (`epick_body.stl`), copiada de [PickNikRobotics/ros2_epick_gripper](https://github.com/PickNikRobotics/ros2_epick_gripper) bajo licencia BSD-3, que permite redistribuirla. La licencia y el commit de origen están en `src/ur3_cell_description/third_party/robotiq_epick/`. El resto de ese repositorio (driver y controladores del gripper real) no se usa.

Todos se declaran en los `package.xml` de este proyecto, así que `rosdep` los instala solos, salvo `ur_robot_driver`: los paquetes de UR no lo declaran y hay que instalarlo a mano (ver la guía).

---

## Guía de instalación paso a paso

Probado en **Ubuntu 24.04** con **ROS 2 Jazzy**.

### 1. Requisitos previos

Necesitas ROS 2 Jazzy instalado ([guía oficial](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)). Después, instala las herramientas de compilación y gestión de dependencias:

```bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-rosdep git

# Solo la primera vez en el equipo
sudo rosdep init
rosdep update
```

### 2. Clonar el repositorio

El repositorio ya es el workspace, así que se clona directamente con el nombre que quieras darle:

```bash
cd ~
git clone https://github.com/francisco-campayo/ur3-ros2-control-moveit.git ur_ws
cd ~/ur_ws
```

### 3. Instalar las dependencias

`rosdep` lee los `package.xml` e instala con `apt` todo lo necesario: los paquetes de Universal Robots, MoveIt 2, Gazebo Harmonic, `gz_ros2_control`, etc.

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y

# Dependencia que los paquetes de UR no declaran, pero que
# necesita el launch de ur_moveit_config
sudo apt install ros-jazzy-ur-robot-driver
```

### 4. Compilar

```bash
colcon build --symlink-install
source install/setup.bash
```

Debe terminar con los dos paquetes en `Finished`.

> 💡 Cada terminal nueva necesita `source ~/ur_ws/install/setup.bash`. Para no repetirlo:
> `echo "source ~/ur_ws/install/setup.bash" >> ~/.bashrc`

### 5. Comprobar que funciona

```bash
# Terminal 1: Gazebo + MoveIt + RViz, con el pilar
ros2 launch ur_moveit_cpp ur3_sim_moveit.launch.py scene:=pillar

# Terminal 2: el robot debe rodear el pilar y terminar sin errores
ros2 launch ur_moveit_cpp run_move_arm.launch.py
```

Debes ver el robot con la ventosa y el pilar verde, tanto en Gazebo como en RViz.

> ℹ️ **La "sombra" naranja del robot aparece tumbada en RViz.** Es el *Goal State* del panel *MotionPlanning*, no el robot real. RViz arranca a la vez que Gazebo, antes de que se publique `/joint_states`, y el plugin lo inicializa con todas las articulaciones a 0 (brazo estirado en horizontal). Es solo visual: `move_group` planifica siempre desde el estado real. Para recolocarla: *MotionPlanning → Planning → Goal State: `<current>` → Update*.

---

## Uso

### Simulación base

```bash
# Con MoveIt y RViz (Fase 2+), con la ventosa EPick montada
ros2 launch ur_moveit_cpp ur3_sim_moveit.launch.py
# Opciones: tool:=none|epick  scene:=none|wall|pillar  use_rviz:=false  gazebo_gui:=false

# Solo control, arrancando el controlador de velocidad (Fase 1)
ros2 launch ur_simulation_gz ur_sim_control.launch.py ur_type:=ur3 \
     initial_joint_controller:=forward_velocity_controller
```

### Fase 1 – Control cinemático (Python)

```bash
# Lazo feedforward + proporcional entre waypoints articulares
ros2 run my_ur_control custom_controller

# Servicio Go Home (necesita scaled_joint_trajectory_controller activo)
ros2 run my_ur_control go_home_service
ros2 service call /go_home std_srvs/srv/SetBool "{data: true}"
```

**Ley de control** de `custom_controller`, por articulación *i*:

$$\dot q_{cmd,i} = \dot q_{ref,i}(t) + K_p\,\big(q_{ref,i}(t) - q_i\big)$$

donde $q_{ref}$ y $\dot q_{ref}$ salen de un polinomio quíntico, que da velocidad y aceleración nulas en los extremos. El paso al siguiente waypoint exige dos condiciones: que haya terminado el tiempo nominal **y** que el error articular máximo sea menor de 0.01 rad.

> **¿Por qué no `ur_sim_moveit.launch.py` de UR?** Por dos motivos. Con las versiones actuales de los paquetes de UR, su RViz no carga el modelo: recibe los límites articulares de `robot_description_planning` con tipos inconsistentes (`double` y `string`). Además, su SRDF no conoce nuestras herramientas. `ur3_sim_moveit.launch.py` lanza los mismos nodos (Gazebo, ros2_control, `move_group`, RViz), pero todos con el URDF/SRDF de `ur3_cell_description`, generados con `MoveItConfigsBuilder`.

### Herramientas

El robot se describe de forma genérica y la herramienta se elige al lanzar:

```bash
ros2 launch ur_moveit_cpp ur3_sim_moveit.launch.py tool:=epick   # por defecto
ros2 launch ur_moveit_cpp ur3_sim_moveit.launch.py tool:=none
```

Cada herramienta es una macro xacro que se monta sobre `tool0` y **siempre crea un link `tcp`** en su punto de trabajo. El grupo de MoveIt `ur_manipulator` termina en `tcp`, así que las poses que se envían a MoveIt son siempre las de la punta de la herramienta activa, como el *tooldata* activo en un robot ABB. El código C++ no depende de la herramienta.

| Herramienta | TCP respecto a `tool0` | Notas |
|---|---|---|
| `none` | 0 mm | `tcp` = brida |
| `epick` | 117.3 mm en Z | Robotiq EPick, cuerpo de 102.3 mm, copa Ø40 × 15 mm, 0.71 kg |

**Añadir una herramienta nueva:**
1. Crear `urdf/tools/tool_<nombre>.xacro` con dos macros: `tool_<nombre>(parent, prefix)`, que debe crear el link `tcp`, y `tool_<nombre>_srdf(prefix)`, con sus `disable_collisions`.
2. Registrarla en `urdf/tools/tools.xacro` (include, lista `available_tools` y los dos `xacro:if`).

La herramienta solo se elige al lanzar la simulación. Los nodos propios (`move_arm`, etc.) **piden el modelo del robot a `move_group` al arrancar** (`include/ur_moveit_cpp/robot_model_utils.hpp`), así que siempre usan la misma herramienta que la simulación y no tienen argumento `tool`. Al arrancar muestran el TCP activo, por ejemplo `TCP respecto a tool0: [0.0000, 0.0000, 0.1173] m`.

### Escenas (obstáculos)

Los obstáculos son parte del **entorno**, no del robot, así que no van en el URDF. Cada escena es un YAML en `ur3_cell_description/scenes/` y se elige al lanzar:

```bash
ros2 launch ur_moveit_cpp ur3_sim_moveit.launch.py scene:=none     # por defecto
ros2 launch ur_moveit_cpp ur3_sim_moveit.launch.py scene:=wall     # muro bajo 20 × 4 × 15 cm en (0.30, 0)
ros2 launch ur_moveit_cpp ur3_sim_moveit.launch.py scene:=pillar   # pilar 6 × 6 × 40 cm en (0.30, 0)
```

Cada escena tiene dos listas: `obstacles` (fijos) y `parts` (piezas que la ventosa puede coger; las tres escenas incluyen una caja de 5 cm y 0.1 kg en (0.30, 0.15)). El mismo archivo se carga en dos sitios: el launch crea en **Gazebo** un modelo por objeto (`ros_gz_sim create`; estático si es obstáculo, con masa si es pieza) y el nodo `scene_loader` lo añade a la escena de planificación de **MoveIt** (`/apply_planning_scene`). Para añadir una escena basta con crear un YAML nuevo (el formato está documentado en `scenes/none.yaml`).

### Pick & place (Fase 3A)

```bash
ros2 launch ur_moveit_cpp ur3_sim_moveit.launch.py scene:=wall     # terminal 1 (cualquier escena)
ros2 launch ur_moveit_cpp run_pick_place.launch.py                 # terminal 2: 1 ciclo
ros2 launch ur_moveit_cpp run_pick_place.launch.py cycles:=4       # la caja va y vuelve
```

Secuencia (poses del TCP, herramienta hacia abajo):

```
HOME ─libre▶ TRÁNSITO ─recta▶ PRE-PICK ─recta▶ PICK ─vacío ON─▶ ─recta▶ PRE-PICK ─recta▶ TRÁNSITO
     ─libre▶ TRÁNSITO ─recta▶ PRE-PLACE ─recta▶ PLACE ─vacío OFF─▶ ─recta▶ PRE-PLACE ─recta▶ TRÁNSITO ▶ HOME
```

- **Altura de tránsito** (`transit_height`, 0.25 m de z del TCP): los desplazamientos entre zonas se hacen a una cota segura por encima de los obstáculos bajos. Allí el camino directo suele estar libre y OMPL lo devuelve tal cual: movimiento corto y repetible en todos los ciclos.

- **Tramos libres:** la pose del TCP se convierte en un objetivo articular con la IK de `move_group` (`/compute_ik`) **partiendo de la configuración actual** (la solución más cercana, como el *confdata* de ABB) y **sin colisiones** (si la más cercana atraviesa un obstáculo, busca otra). OMPL planifica hasta él esquivando los obstáculos. Factor de velocidad `free_velocity` (0.5). HOME es el estado `ready` del SRDF: herramienta hacia abajo, codo arriba.
- **Tramos rectos:** `computeCartesianPath` (paso de 5 mm, se exige ≥ 99 % del tramo) + parametrización temporal con TOTG a `linear_velocity` (0.1).
- **Agarre:** la copa se queda a 2 mm de la caja (`grasp_gap`). El nodo `vacuum_gripper` (servicio `/gripper/set_vacuum`) pega/suelta la caja en Gazebo con el sistema *DetachableJoint*, y la caja se adjunta al `tcp` en MoveIt para que la planificación la tenga en cuenta.
- **Reintentos** por fase; si una fase falla, el nodo se detiene indicando cuál.

**Grabar un experimento** (para las métricas de la Fase 3A.3):

```bash
ros2 launch ur_moveit_cpp run_pick_place.launch.py cycles:=3 record:=true tag:=wall
```

Graba en `experiments/<fecha>_<tag>/` (rosbag2, MCAP) `/joint_states`, `/tf`, `/tf_static` y `/pick_place/events`. Cada fase publica un `ur3_cell_interfaces/msg/PhaseEvent` con su tipo (libre, recta, ventosa), tiempos de inicio y fin (simulación), tiempo de planificación, intentos, fracción del tramo recto y la trayectoria planificada. La carpeta `experiments/` no se sube al repositorio.

**Analizar un experimento:**

```bash
ros2 run ur3_analysis analyze experiments/20261214_133938_wall
# → reports/20261214_133938_wall/{report.md, metrics.csv, cycles.csv, repeatability.csv, *.png}
```

| Métrica | Cómo se calcula |
|---|---|
| Tramos rectos | Distancia del TCP (planificado y ejecutado) a la recta entre los extremos planificados |
| Seguimiento | Distancia de cada punto ejecutado al camino planificado (geométrica) + duración planificada frente a ejecutada |
| Orientación | Ángulo entre el eje Z del TCP y la vertical hacia abajo |
| Longitudes | Recorrido articular Σ\|Δq\| y del TCP, por fase |
| Tiempos | Por ciclo (simulación): movimiento, ventosa y robot parado; planificación (CPU) |
| Repetibilidad | Mismo tramo en ciclos del mismo sentido (1-3-5…, 2-4-6…), remuestreado por longitud de arco |
| Validación | FK propia frente a la de `robot_state_publisher` (`/tf`) en los mismos instantes |

Los tiempos se toman de las marcas de los mensajes (simulación), no de la hora de grabación del bag. Los informes (`reports/`) sí se suben.

> ℹ️ *DetachableJoint* pega la pieza nada más crearse y lo hace a cualquier distancia. `vacuum_gripper` la suelta al arrancar; de momento no comprueba contacto (con una caja no hace falta).

### Fase 2 – Planificación con evasión (C++)

```bash
ros2 launch ur_moveit_cpp ur3_sim_moveit.launch.py scene:=pillar   # terminal 1
ros2 launch ur_moveit_cpp run_move_arm.launch.py                   # terminal 2
```

El nodo:
1. Toma el modelo del robot de `move_group` (los obstáculos los pone la escena elegida al lanzar la simulación).
2. Pide un objetivo **solo de posición** (`setPositionTarget`). Deja libre la orientación de la muñeca para que OMPL tenga más margen para rodear el obstáculo y alejarse de las singularidades.
3. Planifica, ejecuta y **comprueba el resultado de `execute()`**. Si no hay controlador de trayectoria activo, el proceso termina con código 1.

### Cambiar de controlador en caliente

```bash
# Un controlador definido en el YAML no existe hasta que se carga
ros2 control load_controller --set-state inactive forward_velocity_controller

ros2 control switch_controllers \
     --deactivate scaled_joint_trajectory_controller \
     --activate forward_velocity_controller
```

---

## Tests

```bash
colcon test --packages-select my_ur_control ur3_analysis
colcon test-result --verbose

# Validadores independientes (no necesitan ROS en ejecución)
cd src/my_ur_control
python3 test/test_jacobian.py
python3 test/test_trajectory_singularity.py
```

| Test | Qué comprueba |
|---|---|
| `test_trajectory_utils.py` | Perfil trapezoidal: sincronización, límites de velocidad y aceleración, posición final |
| `test_jacobian.py` | El jacobiano analítico frente a la derivada numérica de la FK (error ~1e-10) |
| `test_trajectory_singularity.py` | `σ_min` del jacobiano escalado a lo largo de una trayectoria |
| `test_go_home_service.py` | Integración del servicio con `launch_testing` |
| `ur3_analysis/test_metrics.py` | Métricas con geometrías conocidas (recta, arco, desplazamiento, perfil de movimiento) |
| `ur3_analysis/test_kinematics.py` | FK vectorizada idéntica a la de `ur_kinematics.py`; composición de TF; orden de articulaciones |
| `ur3_analysis/test_experiment.py` | Análisis completo de un pick & place sintético ejecutado de forma exacta |

La ruta de `default_kinematics.yaml` se resuelve en este orden:
1. La variable `UR_KINEMATICS_FILE`.
2. El paquete `ur_description` instalado, vía `ament_index`.
3. `~/ur_ws/src/...` como último recurso.

---

## Problemas resueltos

| Síntoma | Causa | Solución |
|---|---|---|
| `Package '...' not found` | La terminal no tiene cargado el workspace | `source install/setup.bash` |
| `package 'ur_robot_driver' not found` al lanzar la simulación con MoveIt | `ur_moveit_config` lo usa pero no lo declara como dependencia, así que `rosdep` no lo instala | `sudo apt install ros-jazzy-ur-robot-driver` |
| RViz se abre pero no muestra el robot (`... max_acceleration ... is of type {double}, setting it to {string} is not allowed`) | El RViz de `ur_moveit_config` recibe los límites articulares con tipos inconsistentes | Usar `ur3_sim_moveit.launch.py`, con su propio RViz |
| Un nodo lanzado con otra herramienta (`tool:=`) que la simulación planifica sin error, pero con el TCP equivocado | Cada nodo generaba su propio modelo del robot; `move_group` planifica con el suyo, pero funciones como `getCurrentPose()` usan el modelo local del nodo | Los nodos copian `robot_description` y `robot_description_semantic` de `move_group` antes de crear `MoveGroupInterface` |
| `ValidateSolution` rechaza un camino de OMPL que atraviesa un obstáculo fino (`Invalid states at index locations`) | OMPL comprueba colisiones cada `longest_valid_segment_fraction` (0.005) de la extensión del espacio articular; con los límites ±2π del UR son ~0.14 rad, unos 5 cm en la punta | `ompl.ur_manipulator.longest_valid_segment_fraction: 0.0005` en `move_group` |
| Se queda abierta una ventana de Gazebo vacía tras un fallo del launch | El servidor de Gazebo sigue vivo aunque el launch haya muerto | `pkill -f "gz sim"` |
| RViz o el parseo del URDF fallan con un locale en español | Se usa la coma como separador decimal | `SetEnvironmentVariable("LC_NUMERIC", "C")` en el launch |
| Error de Xacro al cargar el modelo en el nodo C++ | Faltan argumentos obligatorios | `MoveItConfigsBuilder` con `mappings={"name": "ur", "ur_type": "ur3"}` |
| `execute()` devuelve `-4` (CONTROL_FAILED) | `scaled_joint_trajectory_controller` está inactivo | Activarlo; el nodo ahora lo detecta y lo informa |
| `no controller with this name exists` | El controlador no estaba cargado en el `controller_manager` | `ros2 control load_controller --set-state inactive ...` |
| Un test de `launch_testing` falla de forma intermitente | `time.sleep()` no ejecuta *callbacks* | `rclpy.spin_once()` en bucle mientras se espera |

**Notas sobre el UR3** (sacadas de los paquetes del fabricante):
- Los *frames* `base` y `base_link` están girados π en Z. `base` coincide con las coordenadas de la consola del robot real.
- El *planning frame* de MoveIt es `world`, unido de forma fija a `base_link` sin desplazamiento. El efector del grupo `ur_manipulator` es `tool0`.
- El límite de `elbow_joint` es ±π. `wrist_3_joint` no tiene límite de posición.

---

## Hoja de ruta

- [x] Control articular por velocidad con perfiles polinómicos
- [x] Servicio *Go Home* con perfil trapezoidal sincronizado
- [x] Modelo cinemático propio y detección de singularidades
- [x] Planificación con MoveIt 2 y evasión de obstáculos
- [x] Herramientas intercambiables por macros xacro (ventosa Robotiq EPick)
- [x] Escenas seleccionables (`scene:=none|wall|pillar`)
- [ ] **3A:** *Pick & place* con tramos cartesianos lineales, comprobación de `fraction`, parametrización temporal con TOTG y métricas de error
- [ ] **3B:** Cámara RGB/RGB-D en el efector final (Gazebo + `ros_gz_bridge`)
- [ ] **3C:** *Pick & place* guiado por visión

---

## Créditos

- Modelo, simulación y configuración de MoveIt del UR3: [Universal Robots](https://github.com/UniversalRobots), bajo sus respectivas licencias.
- Malla de la ventosa Robotiq EPick: [PickNik Robotics](https://github.com/PickNikRobotics/ros2_epick_gripper), BSD-3-Clause.
- Código de `my_ur_control`, `ur3_cell_description` y `ur_moveit_cpp`: Francisco Campayo Jiménez.

## Autor

**Francisco Campayo Jiménez** – Ingeniero robótico
<!-- TODO: LinkedIn / email -->
