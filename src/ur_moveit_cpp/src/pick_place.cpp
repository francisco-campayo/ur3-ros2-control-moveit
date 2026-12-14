// pick_place: ciclo de pick & place con tramos libres (OMPL) y rectos
// (computeCartesianPath), ventosa simulada y la pieza adjunta en MoveIt.
//
//   HOME ─libre▶ TRÁNSITO(A) ─recta▶ PRE-PICK ─recta▶ PICK ─vacío ON + adjuntar─▶
//        ─recta▶ PRE-PICK ─recta▶ TRÁNSITO(A) ─libre▶ TRÁNSITO(B)
//        ─recta▶ PRE-PLACE ─recta▶ PLACE ─vacío OFF + soltar─▶
//        ─recta▶ PRE-PLACE ─recta▶ TRÁNSITO(B) ─(siguiente ciclo o HOME)
//
// TRÁNSITO es una altura segura por encima de los obstáculos bajos: allí el
// camino directo suele estar libre y OMPL lo devuelve tal cual (movimiento
// corto y repetible). Si algo lo bloquea (p. ej. un pilar alto), OMPL lo rodea.
//
// Con cycles > 1 la caja va y vuelve: A→B, B→A, A→B...
// Todas las poses son del TCP (punta de la herramienta), en el planning frame.

#include <chrono>
#include <optional>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <moveit_msgs/srv/get_position_ik.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <ur3_cell_interfaces/msg/phase_event.hpp>

#include "ur_moveit_cpp/robot_model_utils.hpp"

using moveit::planning_interface::MoveGroupInterface;
using moveit::planning_interface::PlanningSceneInterface;
using namespace std::chrono_literals;

namespace
{

struct Params
{
  int cycles;
  std::string home;                 // estado con nombre del SRDF ("ready")
  std::string part;                 // id de la pieza en la escena
  double part_height;               // m
  double surface_z;                 // z de la superficie donde apoya la pieza
  std::vector<double> pick_xy;      // centro de la pieza en A
  std::vector<double> place_xy;     // centro de la pieza en B
  double approach_height;           // altura de PRE-PICK/PRE-PLACE sobre el agarre
  double transit_height;            // z del TCP en los desplazamientos entre zonas
  double grasp_gap;                 // holgura copa-pieza al coger/dejar
  double free_velocity, free_acceleration;      // tramos libres
  double linear_velocity, linear_acceleration;  // tramos rectos
  double eef_step;                  // resolución de computeCartesianPath (m)
  double min_fraction;              // fracción mínima aceptada del tramo recto
  int retries;                      // reintentos por fase
  std::string planner;              // etiqueta del planificador (para las métricas)
  std::vector<std::string> touch_links;
};

Params loadParams(rclcpp::Node & node)
{
  auto get = [&node](const std::string & name, auto default_value) {
      using T = decltype(default_value);
      return node.has_parameter(name) ? node.get_parameter(name).get_value<T>()
                                      : node.declare_parameter<T>(name, default_value);
    };
  Params p;
  p.cycles = static_cast<int>(get("cycles", int64_t{1}));
  p.home = get("home", std::string("ready"));
  p.part = get("part", std::string("caja"));
  p.part_height = get("part_height", 0.05);
  p.surface_z = get("surface_z", 0.0);
  p.pick_xy = get("pick_xy", std::vector<double>{0.30, 0.15});
  p.place_xy = get("place_xy", std::vector<double>{0.30, -0.15});
  p.approach_height = get("approach_height", 0.10);
  p.transit_height = get("transit_height", 0.25);
  p.grasp_gap = get("grasp_gap", 0.002);
  p.free_velocity = get("free_velocity", 0.5);
  p.free_acceleration = get("free_acceleration", 0.5);
  p.linear_velocity = get("linear_velocity", 0.1);
  p.linear_acceleration = get("linear_acceleration", 0.1);
  p.eef_step = get("eef_step", 0.005);
  p.min_fraction = get("min_fraction", 0.99);
  p.retries = static_cast<int>(get("retries", int64_t{3}));
  p.planner = get("planner", std::string("rrtconnect"));
  p.touch_links = get("touch_links",
                      std::vector<std::string>{"epick_suction_cup", "epick_body"});

  if (p.cycles < 1) {throw std::runtime_error("'cycles' debe ser >= 1");}
  if (p.pick_xy.size() != 2 || p.place_xy.size() != 2) {
    throw std::runtime_error("'pick_xy' y 'place_xy' deben tener 2 valores");
  }
  return p;
}

class PickPlace
{
public:
  PickPlace(rclcpp::Node::SharedPtr node, MoveGroupInterface & mg, Params params)
  : node_(std::move(node)), mg_(mg), p_(std::move(params))
  {
    vacuum_ = node_->create_client<std_srvs::srv::SetBool>("/gripper/set_vacuum");
    ik_ = node_->create_client<moveit_msgs::srv::GetPositionIK>("/compute_ik");
    // Reliable + historial amplio: no se debe perder ningún evento (los graba rosbag2)
    events_ = node_->create_publisher<ur3_cell_interfaces::msg::PhaseEvent>(
      "/pick_place/events", rclcpp::QoS(100).reliable());
  }

  /// Ejecuta todos los ciclos. Lanza std::runtime_error con la fase que falló.
  void run()
  {
    if (!ik_->wait_for_service(10s)) {
      throw std::runtime_error("No está el servicio /compute_ik (move_group)");
    }
    if (!vacuum_->wait_for_service(10s)) {
      throw std::runtime_error("No está el servicio /gripper/set_vacuum (vacuum_gripper)");
    }

    cycle_ = 0;
    phase("HOME inicial", "home");
    moveHome();

    for (int i = 0; i < p_.cycles; ++i) {
      const bool forward = (i % 2 == 0);
      const auto & from = forward ? p_.pick_xy : p_.place_xy;
      const auto & to = forward ? p_.place_xy : p_.pick_xy;

      cycle_ = i + 1;
      RCLCPP_INFO(log(), "===== Ciclo %d/%d: (%.2f, %.2f) -> (%.2f, %.2f) =====",
                  i + 1, p_.cycles, from[0], from[1], to[0], to[1]);
      const auto t0 = node_->now();
      pickAndPlace(from, to);
      RCLCPP_INFO(log(), "Ciclo %d completado en %.2f s (tiempo de simulación)",
                  i + 1, (node_->now() - t0).seconds());
    }

    cycle_ = 0;
    phase("HOME final", "home");
    moveHome();
    closeEvent(true);
    RCLCPP_INFO(log(), "Pick & place terminado: %d ciclo(s).", p_.cycles);
  }

private:
  rclcpp::Logger log() const {return node_->get_logger();}

  // Empieza una fase: cierra (y publica) la anterior y abre su evento.
  // kind: free | linear | gripper | home
  void phase(const std::string & name, const std::string & kind)
  {
    closeEvent(true);
    current_phase_ = name;
    ur3_cell_interfaces::msg::PhaseEvent ev;
    ev.cycle = cycle_;
    ev.phase = name;
    ev.kind = kind;
    ev.planner = p_.planner;
    ev.start = node_->now();
    ev.cartesian_fraction = -1.0;
    event_ = ev;
    RCLCPP_INFO(log(), "--> %s", name.c_str());
  }

  void closeEvent(bool success, const std::string & message = "")
  {
    if (!event_) {return;}
    event_->end = node_->now();
    event_->success = success;
    event_->message = message;
    events_->publish(*event_);
    event_.reset();
  }

  [[noreturn]] void fail(const std::string & why)
  {
    closeEvent(false, why);
    throw std::runtime_error("Fase '" + current_phase_ + "': " + why);
  }

  // Datos de planificación de la fase en curso (se acumulan entre intentos)
  void recordPlanning(double seconds, int attempts,
                      const trajectory_msgs::msg::JointTrajectory * planned, double fraction = -1.0)
  {
    if (!event_) {return;}
    event_->planning_time += seconds;
    event_->attempts += attempts;
    if (planned) {event_->planned = *planned;}
    if (fraction >= 0.0) {event_->cartesian_fraction = fraction;}
  }

  // TCP mirando hacia abajo: giro de pi alrededor de X -> cuaternión (1, 0, 0, 0)
  geometry_msgs::msg::Pose tcpPose(const std::vector<double> & xy, double z) const
  {
    geometry_msgs::msg::Pose pose;
    pose.position.x = xy[0];
    pose.position.y = xy[1];
    pose.position.z = z;
    pose.orientation.x = 1.0;
    pose.orientation.y = 0.0;
    pose.orientation.z = 0.0;
    pose.orientation.w = 0.0;
    return pose;
  }

  double graspZ() const {return p_.surface_z + p_.part_height + p_.grasp_gap;}
  double approachZ() const {return graspZ() + p_.approach_height;}

  // La altura de tránsito solo se usa si está por encima de PRE-PICK/PRE-PLACE
  bool useTransit() const {return p_.transit_height > approachZ() + 1e-3;}
  double travelZ() const {return useTransit() ? p_.transit_height : approachZ();}

  // Tramo recto vertical entre PRE-x y la altura de tránsito (si se usa)
  void transitLinear(const std::vector<double> & xy, bool up, const std::string & zone)
  {
    if (!useTransit()) {return;}
    phase(up ? "TRÁNSITO sobre " + zone + " (subida recta)"
             : "PRE-" + zone + " (bajada recta desde tránsito)", "linear");
    moveLinear(tcpPose(xy, up ? p_.transit_height : approachZ()));
  }

  void pickAndPlace(const std::vector<double> & from, const std::vector<double> & to)
  {
    phase(useTransit() ? "TRÁNSITO sobre PICK (libre)" : "PRE-PICK (libre)", "free");
    moveFree(tcpPose(from, travelZ()));
    transitLinear(from, false, "PICK");
    phase("PICK (bajada recta)", "linear");
    moveLinear(tcpPose(from, graspZ()));
    phase("COGER (vacío ON)", "gripper");
    setVacuum(true);
    attachPart();
    phase("PRE-PICK (subida recta)", "linear");
    moveLinear(tcpPose(from, approachZ()));
    transitLinear(from, true, "PICK");

    phase(useTransit() ? "TRÁNSITO sobre PLACE (libre, con la pieza)"
                       : "PRE-PLACE (libre, con la pieza)", "free");
    moveFree(tcpPose(to, travelZ()));
    transitLinear(to, false, "PLACE");
    phase("PLACE (bajada recta)", "linear");
    moveLinear(tcpPose(to, graspZ()));
    phase("SOLTAR (vacío OFF)", "gripper");
    setVacuum(false);
    detachPart();
    phase("PRE-PLACE (subida recta)", "linear");
    moveLinear(tcpPose(to, approachZ()));
    transitLinear(to, true, "PLACE");
  }

  void moveHome()
  {
    mg_.setNamedTarget(p_.home);
    planAndExecute();
  }

  // Tramo libre a una pose del TCP.
  //
  // NO se usa setPoseTarget: con un objetivo de pose, OMPL muestrea soluciones
  // de IK AL AZAR entre las hasta 8 configuraciones del UR (y con giros de 2*pi
  // en las muñecas). El robot acaba en una configuración arbitraria, a veces
  // dando vueltas para llegar, y con articulaciones cerca de sus límites.
  // Aquí se resuelve la IK partiendo del estado ACTUAL (la solución más
  // cercana: misma configuración de hombro/codo/muñeca, como el confdata de
  // ABB) y se planifica a ese objetivo articular.
  //
  // La IK la resuelve move_group (/compute_ik) con avoid_collisions: conoce la
  // escena (obstáculos y pieza adjunta). Si la solución más cercana choca
  // (p. ej. el brazo atraviesa el pilar), busca otra configuración válida.
  void moveFree(const geometry_msgs::msg::Pose & target)
  {
    auto request = std::make_shared<moveit_msgs::srv::GetPositionIK::Request>();
    auto & ik = request->ik_request;
    ik.group_name = mg_.getName();
    moveit::core::robotStateToRobotStateMsg(*mg_.getCurrentState(), ik.robot_state);  // semilla
    ik.avoid_collisions = true;
    ik.ik_link_name = mg_.getEndEffectorLink();
    ik.pose_stamped.header.frame_id = mg_.getPlanningFrame();
    ik.pose_stamped.pose = target;
    ik.timeout = rclcpp::Duration::from_seconds(1.0);

    auto future = ik_->async_send_request(request);
    if (future.wait_for(5s) != std::future_status::ready) {fail("/compute_ik no respondió");}
    const auto response = future.get();
    if (response->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
      fail("no hay IK libre de colisiones para el objetivo (código " +
           std::to_string(response->error_code.val) + ")");
    }
    mg_.setJointValueTarget(response->solution.joint_state);
    planAndExecute();
    logJoints("Configuración alcanzada");
  }

  void logJoints(const std::string & label)
  {
    const auto state = mg_.getCurrentState();
    std::vector<double> q;
    state->copyJointGroupPositions(mg_.getName(), q);
    std::string text;
    for (double v : q) {text += std::to_string(v).substr(0, 6) + " ";}
    RCLCPP_INFO(log(), "%s [rad]: %s", label.c_str(), text.c_str());
  }

  void planAndExecute()
  {
    mg_.setMaxVelocityScalingFactor(p_.free_velocity);
    mg_.setMaxAccelerationScalingFactor(p_.free_acceleration);

    MoveGroupInterface::Plan plan;
    for (int attempt = 1; attempt <= p_.retries; ++attempt) {
      const auto t0 = std::chrono::steady_clock::now();
      const bool ok = (mg_.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
      recordPlanning(secondsSince(t0), 1, ok ? &plan.trajectory.joint_trajectory : nullptr);
      if (ok) {
        checkExecution(mg_.execute(plan));
        return;
      }
      RCLCPP_WARN(log(), "Planificación fallida (intento %d/%d)", attempt, p_.retries);
    }
    fail("no se encontró un camino libre de colisiones");
  }

  void moveLinear(const geometry_msgs::msg::Pose & target)
  {
    const std::vector<geometry_msgs::msg::Pose> waypoints{target};
    moveit_msgs::msg::RobotTrajectory trajectory;

    double fraction = 0.0;
    moveit_msgs::msg::MoveItErrorCodes error;
    for (int attempt = 1; attempt <= p_.retries; ++attempt) {
      const auto t0 = std::chrono::steady_clock::now();
      fraction = mg_.computeCartesianPath(waypoints, p_.eef_step, trajectory, true, &error);
      recordPlanning(secondsSince(t0), 1, nullptr, fraction);
      if (fraction >= p_.min_fraction) {break;}
      RCLCPP_WARN(log(), "Tramo recto incompleto: %.1f %% (código MoveIt %d, intento %d/%d)",
                  fraction * 100.0, error.val, attempt, p_.retries);
    }
    if (fraction < p_.min_fraction) {
      logJoints("Articulaciones al fallar");
      fail("tramo recto incompleto (" + std::to_string(fraction * 100.0) + " %)");
    }

    // Tiempos con TOTG a la velocidad de los tramos rectos
    robot_trajectory::RobotTrajectory rt(mg_.getRobotModel(), mg_.getName());
    rt.setRobotTrajectoryMsg(*mg_.getCurrentState(), trajectory);
    trajectory_processing::TimeOptimalTrajectoryGeneration totg;
    if (!totg.computeTimeStamps(rt, p_.linear_velocity, p_.linear_acceleration)) {
      fail("no se pudo parametrizar en el tiempo el tramo recto");
    }
    rt.getRobotTrajectoryMsg(trajectory);
    recordPlanning(0.0, 0, &trajectory.joint_trajectory);
    checkExecution(mg_.execute(trajectory));
  }

  static double secondsSince(std::chrono::steady_clock::time_point t0)
  {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  }

  void checkExecution(const moveit::core::MoveItErrorCode & result)
  {
    if (result != moveit::core::MoveItErrorCode::SUCCESS) {
      fail("la ejecución falló (código " + std::to_string(result.val) + ")");
    }
  }

  void setVacuum(bool on)
  {
    auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
    request->data = on;
    auto future = vacuum_->async_send_request(request);
    // El nodo ya está en un executor (otro hilo): aquí solo se espera.
    if (future.wait_for(5s) != std::future_status::ready) {
      fail("la ventosa no respondió");
    }
    const auto response = future.get();
    if (!response->success) {fail(response->message);}
    RCLCPP_INFO(log(), "%s", response->message.c_str());
  }

  void attachPart()
  {
    moveit_msgs::msg::AttachedCollisionObject aco;
    aco.link_name = mg_.getEndEffectorLink();
    aco.object.id = p_.part;
    aco.object.operation = moveit_msgs::msg::CollisionObject::ADD;
    aco.touch_links = p_.touch_links;
    if (!psi_.applyAttachedCollisionObject(aco)) {fail("MoveIt no adjuntó la pieza");}
  }

  void detachPart()
  {
    moveit_msgs::msg::AttachedCollisionObject aco;
    aco.link_name = mg_.getEndEffectorLink();
    aco.object.id = p_.part;
    aco.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    if (!psi_.applyAttachedCollisionObject(aco)) {fail("MoveIt no soltó la pieza");}
  }

  rclcpp::Node::SharedPtr node_;
  MoveGroupInterface & mg_;
  Params p_;
  PlanningSceneInterface psi_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr vacuum_;
  rclcpp::Client<moveit_msgs::srv::GetPositionIK>::SharedPtr ik_;
  std::string current_phase_;
  int cycle_{0};
  std::optional<ur3_cell_interfaces::msg::PhaseEvent> event_;
  rclcpp::Publisher<ur3_cell_interfaces::msg::PhaseEvent>::SharedPtr events_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
    "pick_place",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() {executor.spin();});

  int exit_code = 0;
  try {
    const auto params = loadParams(*node);
    ur_moveit_cpp::loadRobotModelFromMoveGroup(node);

    MoveGroupInterface move_group(node, "ur_manipulator");
    move_group.setNumPlanningAttempts(5);
    move_group.setPlanningTime(5.0);
    ur_moveit_cpp::logToolInfo(node, move_group);

    PickPlace(node, move_group, params).run();
  } catch (const std::exception & e) {
    RCLCPP_FATAL(node->get_logger(), "%s", e.what());
    exit_code = 1;
  }

  executor.cancel();
  spinner.join();
  rclcpp::shutdown();
  return exit_code;
}
