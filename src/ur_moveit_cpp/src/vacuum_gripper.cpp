// vacuum_gripper: ventosa simulada sobre el sistema DetachableJoint de Gazebo.
//
// Interfaz (la que usaría un driver de ventosa sencillo):
//   servicio  /gripper/set_vacuum  (std_srvs/SetBool)  true = vacío ON (coger)
//                                                      false = vacío OFF (soltar)
//   topic     /gripper/state       (std_msgs/String)   "released" | "holding"
//
// Por debajo, para cada pieza P (parámetro 'parts'):
//   /vacuum/P/attach, /vacuum/P/detach  (std_msgs/Empty, puenteados a Gazebo)
//   /vacuum/P/state                     (std_msgs/String: "attached" | "detached")
//
// Detalles de DetachableJoint que este nodo gestiona:
//   - Pega la pieza en cuanto ésta aparece en el mundo. Mientras el vacío esté
//     en OFF, cada vez que llegue "attached" se manda un detach.
//   - Ignora un detach si todavía no ha pegado, y solo publica su estado
//     cuando cambia (un mensaje perdido no se repite). Por eso, al arrancar,
//     un timer repite el detach hasta ver "detached" de todas las piezas.
//   - Pega a cualquier distancia. De momento el nodo NO comprueba contacto:
//     al activar el vacío coge todas las piezas configuradas (con una sola caja
//     es lo correcto). La detección de contacto queda para más adelante.

#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>

using namespace std::chrono_literals;

class VacuumGripper : public rclcpp::Node
{
public:
  VacuumGripper()
  : Node("vacuum_gripper")
  {
    const auto parts = declare_parameter<std::vector<std::string>>(
      "parts", std::vector<std::string>{});
    timeout_ = std::chrono::duration<double>(declare_parameter<double>("timeout", 2.0));

    // Las suscripciones van en un grupo distinto al servicio: así pueden
    // ejecutarse (en otro hilo) mientras el servicio espera la confirmación.
    sub_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    srv_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions sub_options;
    sub_options.callback_group = sub_group_;

    for (const auto & name : parts) {
      auto part = std::make_shared<Part>();
      part->attach = create_publisher<std_msgs::msg::Empty>("/vacuum/" + name + "/attach", 10);
      part->detach = create_publisher<std_msgs::msg::Empty>("/vacuum/" + name + "/detach", 10);
      part->state = create_subscription<std_msgs::msg::String>(
        "/vacuum/" + name + "/state", 10,
        [this, name, raw = part.get()](const std_msgs::msg::String & msg) {
          onPartState(name, *raw, msg.data);
        },
        sub_options);
      parts_[name] = part;
    }

    state_pub_ = create_publisher<std_msgs::msg::String>(
      "/gripper/state", rclcpp::QoS(1).transient_local());
    service_ = create_service<std_srvs::srv::SetBool>(
      "/gripper/set_vacuum",
      [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
      std::shared_ptr<std_srvs::srv::SetBool::Response> res) {onSetVacuum(*req, *res);},
      rclcpp::ServicesQoS(), srv_group_);

    // Arranque: soltar las piezas que Gazebo pega al crearlas
    startup_timer_ = create_wall_timer(500ms, [this]() {onStartupTimer();}, sub_group_);
    startup_deadline_ = std::chrono::steady_clock::now() + 60s;

    publishState();
    RCLCPP_INFO(get_logger(), "Ventosa lista (%zu pieza(s)). Vacío OFF.", parts_.size());
  }

private:
  struct Part
  {
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr attach;
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr detach;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state;
    std::atomic<bool> attached{false};
    std::atomic<bool> seen_detached{false};  // ya confirmada suelta al menos una vez
  };

  void onPartState(const std::string & name, Part & part, const std::string & state)
  {
    part.attached = (state == "attached");
    if (!part.attached) {part.seen_detached = true;}
    // Pegada sin que se haya pedido (arranque de Gazebo): se suelta.
    if (part.attached && !vacuum_on_) {
      RCLCPP_INFO(get_logger(), "'%s' pegada sin vacío (arranque): soltando.", name.c_str());
      part.detach->publish(std_msgs::msg::Empty());
    }
  }

  void onStartupTimer()
  {
    bool all_released = true;
    for (auto & [name, part] : parts_) {
      if (!part->seen_detached && !vacuum_on_) {
        part->detach->publish(std_msgs::msg::Empty());
        all_released = false;
      }
    }
    if (all_released) {
      RCLCPP_INFO(get_logger(), "Piezas sueltas tras el arranque de Gazebo.");
      startup_timer_->cancel();
    } else if (std::chrono::steady_clock::now() > startup_deadline_) {
      RCLCPP_WARN(get_logger(), "Gazebo no confirmó que las piezas estén sueltas (60 s).");
      startup_timer_->cancel();
    }
  }

  void onSetVacuum(const std_srvs::srv::SetBool::Request & req,
                   std_srvs::srv::SetBool::Response & res)
  {
    vacuum_on_ = req.data;
    for (auto & [name, part] : parts_) {
      (req.data ? part->attach : part->detach)->publish(std_msgs::msg::Empty());
    }

    // Espera a que Gazebo confirme el nuevo estado de todas las piezas.
    const auto deadline = std::chrono::steady_clock::now() + timeout_;
    bool confirmed = false;
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      confirmed = true;
      for (const auto & [name, part] : parts_) {
        confirmed &= (part->attached == req.data);
      }
      if (confirmed) {break;}
      std::this_thread::sleep_for(10ms);
    }

    res.success = confirmed;
    res.message = confirmed
      ? (req.data ? "Vacío ON: pieza sujeta" : "Vacío OFF: pieza soltada")
      : "Gazebo no confirmó el cambio de la ventosa";
    publishState();
    if (confirmed) {
      RCLCPP_INFO(get_logger(), "%s", res.message.c_str());
    } else {
      RCLCPP_ERROR(get_logger(), "%s", res.message.c_str());
    }
  }

  void publishState()
  {
    std_msgs::msg::String msg;
    msg.data = vacuum_on_ ? "holding" : "released";
    state_pub_->publish(msg);
  }

  std::map<std::string, std::shared_ptr<Part>> parts_;
  std::atomic<bool> vacuum_on_{false};
  std::chrono::duration<double> timeout_{2.0};
  rclcpp::CallbackGroup::SharedPtr sub_group_;
  rclcpp::CallbackGroup::SharedPtr srv_group_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr service_;
  rclcpp::TimerBase::SharedPtr startup_timer_;
  std::chrono::steady_clock::time_point startup_deadline_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<VacuumGripper>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
