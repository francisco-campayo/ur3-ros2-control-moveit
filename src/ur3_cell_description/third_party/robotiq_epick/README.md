# Robotiq EPick – malla de terceros

| | |
|---|---|
| Origen | [PickNikRobotics/ros2_epick_gripper](https://github.com/PickNikRobotics/ros2_epick_gripper), paquete `epick_description` |
| Commit | `d07391307d2d16cacf88daa168ce02839589397e` (08/09/2026) |
| Licencia | BSD-3-Clause, copia íntegra en [`LICENSE`](LICENSE) |
| Archivo copiado | `meshes/visual/epick_body.stl` → `meshes/epick_body.stl` (sin modificar) |

Solo se copia la malla visual del cuerpo de la EPick. Las macros xacro de
este proyecto (`urdf/tools/tool_epick.xacro`) están escritas desde cero,
tomando como referencia la geometría de `epick_body.xacro` del repositorio
original (longitud del cuerpo 102.3 mm, cilindro de colisión de 44 mm de
radio, malla en mm con origen en la base).

No se usa el resto del repositorio (driver, controladores, hardware de
ros2_control) para no depender del puerto serie del gripper real. Si en el
futuro hiciera falta, se puede traer desde el repositorio original.
