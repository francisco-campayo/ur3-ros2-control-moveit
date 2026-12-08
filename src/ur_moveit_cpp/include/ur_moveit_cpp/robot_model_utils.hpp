// Utilidades para que los nodos de la celda usen el MISMO modelo del robot
// (URDF + SRDF, es decir, la misma herramienta) que move_group.
#pragma once

#include <chrono>
#include <stdexcept>
#include <string>
#include <vector>

#include <moveit/move_group_interface/move_group_interface.hpp>
#include <rclcpp/rclcpp.hpp>

namespace ur_moveit_cpp
{

/// Copia 'robot_description' y 'robot_description_semantic' de move_group a
/// los parámetros de `node`.
///
/// Hay que llamarla ANTES de crear MoveGroupInterface: así el modelo local del
/// nodo (el que usan getCurrentPose(), etc.) es siempre el de la simulación,
/// sea cual sea la herramienta con la que se lanzó.
///
/// Usa un nodo auxiliar propio porque SyncParametersClient necesita hacer
/// spin, y `node` normalmente ya está en el executor del programa.
inline void loadRobotModelFromMoveGroup(
  const rclcpp::Node::SharedPtr & node,
  const std::string & move_group_node = "move_group",
  std::chrono::seconds timeout = std::chrono::seconds(30))
{
  auto helper = rclcpp::Node::make_shared(std::string(node->get_name()) + "_model_loader");
  auto client = std::make_shared<rclcpp::SyncParametersClient>(helper, move_group_node);

  RCLCPP_INFO(node->get_logger(), "Esperando a '%s' para obtener el modelo del robot...",
              move_group_node.c_str());
  if (!client->wait_for_service(timeout)) {
    throw std::runtime_error("No se encontró el nodo '" + move_group_node +
                             "'. ¿Está lanzada la simulación (ur3_sim_moveit.launch.py)?");
  }

  const std::vector<std::string> names{"robot_description", "robot_description_semantic"};
  const auto params = client->get_parameters(names, timeout);
  if (params.size() != names.size()) {
    throw std::runtime_error("move_group no devolvió el modelo del robot");
  }

  for (const auto & p : params) {
    if (p.get_type() != rclcpp::ParameterType::PARAMETER_STRING || p.as_string().empty()) {
      throw std::runtime_error("Parámetro vacío en move_group: " + p.get_name());
    }
    if (node->has_parameter(p.get_name())) {
      node->set_parameter(p);
    } else {
      node->declare_parameter(p.get_name(), p.as_string());
    }
  }
  RCLCPP_INFO(node->get_logger(), "Modelo del robot cargado desde '%s'.", move_group_node.c_str());
}

/// Muestra dónde está el TCP de la herramienta montada respecto a la brida.
inline void logToolInfo(
  const rclcpp::Node::SharedPtr & node,
  const moveit::planning_interface::MoveGroupInterface & move_group,
  const std::string & flange_link = "tool0")
{
  moveit::core::RobotState state(move_group.getRobotModel());
  state.setToDefaultValues();
  const std::string tcp = move_group.getEndEffectorLink();
  const Eigen::Vector3d offset =
    (state.getGlobalLinkTransform(flange_link).inverse() *
     state.getGlobalLinkTransform(tcp)).translation();

  RCLCPP_INFO(node->get_logger(),
              "Planning frame: %s | TCP: %s | TCP respecto a %s: [%.4f, %.4f, %.4f] m",
              move_group.getPlanningFrame().c_str(), tcp.c_str(), flange_link.c_str(),
              offset.x(), offset.y(), offset.z());
}

}  // namespace ur_moveit_cpp
