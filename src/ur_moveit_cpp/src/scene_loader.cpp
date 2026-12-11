// scene_loader: carga una escena (obstáculos) en la planning scene de MoveIt.
//
// La escena se recibe como parámetros de ROS 2 (archivos de
// ur3_cell_description/scenes/*.yaml). Los mismos archivos los usa el launch
// para crear los modelos en Gazebo.
//
// Obstáculos ('obstacles') y piezas ('parts') entran igual en MoveIt: una
// pieza es un obstáculo más hasta que la ventosa la coge (se adjunta al TCP).
//
// Usa directamente el servicio /apply_planning_scene de move_group: es
// síncrono, así que al terminar el nodo los objetos ya están en la escena.

#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/object_color.hpp>
#include <moveit_msgs/msg/planning_scene.hpp>
#include <moveit_msgs/srv/apply_planning_scene.hpp>
#include <rclcpp/rclcpp.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

using namespace std::chrono_literals;

namespace
{

struct SceneObject
{
  moveit_msgs::msg::CollisionObject collision;
  moveit_msgs::msg::ObjectColor color;
};

geometry_msgs::msg::Quaternion quaternionFromRPY(double roll, double pitch, double yaw)
{
  const double cr = std::cos(roll / 2), sr = std::sin(roll / 2);
  const double cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
  const double cy = std::cos(yaw / 2), sy = std::sin(yaw / 2);
  geometry_msgs::msg::Quaternion q;
  q.w = cr * cp * cy + sr * sp * sy;
  q.x = sr * cp * cy - cr * sp * sy;
  q.y = cr * sp * cy + sr * cp * sy;
  q.z = cr * cp * sy - sr * sp * cy;
  return q;
}

std::vector<double> getVector(rclcpp::Node & node, const std::string & name, std::size_t size,
                              const std::vector<double> & default_value = {})
{
  const auto value = default_value.empty()
    ? node.declare_parameter<std::vector<double>>(name)
    : node.declare_parameter<std::vector<double>>(name, default_value);
  if (value.size() != size) {
    throw std::runtime_error("'" + name + "' debe tener " + std::to_string(size) + " valores");
  }
  return value;
}

SceneObject loadObject(rclcpp::Node & node, const std::string & id, const std::string & frame_id)
{
  SceneObject obj;
  auto & co = obj.collision;
  co.header.frame_id = frame_id;
  co.id = id;
  co.operation = moveit_msgs::msg::CollisionObject::ADD;

  // 'dimensions' es un BoundedVector<double, 3> (tamaño máximo fijado en el
  // .msg), no un std::vector: no admite asignar un std::vector directamente.
  shape_msgs::msg::SolidPrimitive primitive;
  const auto shape = node.declare_parameter<std::string>(id + ".shape");
  if (shape == "box") {
    primitive.type = shape_msgs::msg::SolidPrimitive::BOX;
    for (double d : getVector(node, id + ".dimensions", 3)) {primitive.dimensions.push_back(d);}
  } else if (shape == "cylinder") {
    // [altura, radio], mismo orden que SolidPrimitive::CYLINDER_HEIGHT/RADIUS
    primitive.type = shape_msgs::msg::SolidPrimitive::CYLINDER;
    for (double d : getVector(node, id + ".dimensions", 2)) {primitive.dimensions.push_back(d);}
  } else {
    throw std::runtime_error("Forma desconocida '" + shape + "' en '" + id + "' (box | cylinder)");
  }

  const auto p = getVector(node, id + ".position", 3);
  const auto rpy = getVector(node, id + ".rpy", 3, {0.0, 0.0, 0.0});
  geometry_msgs::msg::Pose pose;
  pose.position.x = p[0];
  pose.position.y = p[1];
  pose.position.z = p[2];
  pose.orientation = quaternionFromRPY(rpy[0], rpy[1], rpy[2]);

  co.primitives.push_back(primitive);
  co.primitive_poses.push_back(pose);

  const auto c = getVector(node, id + ".color", 4, {0.5, 0.5, 0.5, 1.0});
  obj.color.id = id;
  obj.color.color.r = static_cast<float>(c[0]);
  obj.color.color.g = static_cast<float>(c[1]);
  obj.color.color.b = static_cast<float>(c[2]);
  obj.color.color.a = static_cast<float>(c[3]);
  return obj;
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("scene_loader");
  const auto log = node->get_logger();

  int exit_code = 0;
  try {
    const auto frame_id = node->declare_parameter<std::string>("frame_id", "world");
    auto names = node->declare_parameter<std::vector<std::string>>(
      "obstacles", std::vector<std::string>{});
    const auto parts = node->declare_parameter<std::vector<std::string>>(
      "parts", std::vector<std::string>{});
    names.insert(names.end(), parts.begin(), parts.end());
    const auto timeout = std::chrono::duration<double>(
      node->declare_parameter<double>("timeout", 60.0));

    moveit_msgs::msg::PlanningScene scene;
    scene.is_diff = true;
    for (const auto & name : names) {
      const auto obj = loadObject(*node, name, frame_id);
      scene.world.collision_objects.push_back(obj.collision);
      scene.object_colors.push_back(obj.color);
      RCLCPP_INFO(log, "Objeto '%s' preparado", name.c_str());
    }

    if (names.empty()) {
      RCLCPP_INFO(log, "Escena vacía: no hay objetos que añadir.");
    } else {
      auto client = node->create_client<moveit_msgs::srv::ApplyPlanningScene>(
        "/apply_planning_scene");
      RCLCPP_INFO(log, "Esperando a move_group (/apply_planning_scene)...");
      if (!client->wait_for_service(timeout)) {
        throw std::runtime_error("move_group no está disponible");
      }

      auto request = std::make_shared<moveit_msgs::srv::ApplyPlanningScene::Request>();
      request->scene = scene;
      auto future = client->async_send_request(request);
      if (rclcpp::spin_until_future_complete(node, future, timeout) !=
        rclcpp::FutureReturnCode::SUCCESS || !future.get()->success)
      {
        throw std::runtime_error("move_group no aplicó la escena");
      }
      RCLCPP_INFO(log, "Escena cargada en MoveIt: %zu objeto(s).", names.size());
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(log, "%s", e.what());
    exit_code = 1;
  }

  rclcpp::shutdown();
  return exit_code;
}
