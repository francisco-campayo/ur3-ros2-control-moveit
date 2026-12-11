#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>              
#include <thread>

#include "ur_moveit_cpp/robot_model_utils.hpp"

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>(
        "ur_move_cpp_node",
        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)
    );

    // Empleamos hilos para no bloquear el programa, es necesario
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spinner_thread([&executor]() { executor.spin(); });

    using moveit::planning_interface::MoveGroupInterface;       // Controlar el brazo

    // Modelo del robot (URDF + SRDF, con la herramienta montada) tomado de
    // move_group: así el nodo nunca usa una herramienta distinta a la simulación.
    try {
        ur_moveit_cpp::loadRobotModelFromMoveGroup(node);
    } catch (const std::exception & e) {
        RCLCPP_FATAL(node->get_logger(), "%s", e.what());
        executor.cancel();
        spinner_thread.join();
        rclcpp::shutdown();
        return 1;
    }

    MoveGroupInterface move_group(node, "ur_manipulator");

    // Información útil: frame de planificación, TCP activo y su offset
    ur_moveit_cpp::logToolInfo(node, move_group);

    // Varios intentos: el objetivo de solo posición se resuelve muestreando IK
    // al azar y un único intento puede fallar aunque exista solución.
    move_group.setNumPlanningAttempts(5);
    move_group.setPlanningTime(5.0);

    // Los obstáculos ya no se crean aquí: los carga la escena elegida al lanzar
    // la simulación (scene:=none|wall|pillar, nodo scene_loader).

    // Bloque de código para elegir pose estricta del robot
    // geometry_msgs::msg::Pose target_pose;
    // target_pose.orientation.w = 1.0;
    // target_pose.position.x = 0.45; 
    // target_pose.position.y = 0.15;
    // target_pose.position.z = 0.20;
    
    // 2. DEFINIR OBJETIVO CARTESIANO (Solo XYZ, ignorando la rotación de la muñeca)
    // Nos movemos a la izquierda del pilar y un poco hacia adelante. 
    // La distancia total es de unos 350 mm, perfectamente dentro del radio del UR3.
    move_group.setPositionTarget(0.20, 0.25, 0.30);     // Mandamos la pose a la que queremos que llegue el robot

    // --- 3. PLANIFICAR Y EJECUTAR ---
    // OMPL es aleatorio y su comprobación de colisiones entre estados es
    // discreta: un camino que roza el obstáculo puede ser rechazado después
    // por la validación densa (ValidateSolution). Se reintenta unas veces.
    MoveGroupInterface::Plan my_plan;
    constexpr int kMaxPlanRetries = 3;
    bool success = false;
    for (int attempt = 1; attempt <= kMaxPlanRetries && !success; ++attempt) {
        RCLCPP_INFO(node->get_logger(), "Planificando (intento %d/%d)...", attempt, kMaxPlanRetries);
        success = (move_group.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
    }

    if (success) {
        RCLCPP_INFO(node->get_logger(), "¡Ruta segura encontrada! Moviendo robot...");
        // execute() también puede fallar (p. ej. controlador de trayectoria inactivo)
        const auto exec_result = move_group.execute(my_plan);
        if (exec_result != moveit::core::MoveItErrorCode::SUCCESS) {
            RCLCPP_ERROR(node->get_logger(),
                         "La ejecución falló (código %d). ¿Está activo "
                         "scaled_joint_trajectory_controller?", exec_result.val);
            success = false;
        }
    } else {
        RCLCPP_ERROR(node->get_logger(), "Colisión inminente: Imposible encontrar ruta segura.");
    }

    // Cierre ordenado: parar el executor, esperar al hilo y luego apagar ROS
    executor.cancel();
    spinner_thread.join();
    rclcpp::shutdown();
    return success ? 0 : 1;
}