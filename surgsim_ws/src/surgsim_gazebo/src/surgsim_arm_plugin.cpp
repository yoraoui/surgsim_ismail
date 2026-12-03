// =============================================================================
//  surgsim_arm_plugin — Plugin Gazebo (classic 11) pour le bras esclave
// -----------------------------------------------------------------------------
//  Rôle (couche "matériel simulé" du robot esclave) :
//    * Asservissement en position PID de chaque articulation (boucle 1 kHz,
//      au pas de la physique). Consignes reçues sur  <ns>/joint_commands
//      (sensor_msgs/JointState : name[] + position[] [+ velocity[]]).
//    * Publication de l'état articulaire sur        <ns>/joint_states
//    * Capteur d'effort virtuel : effort de contact environnement -> outil,
//      mesuré sur l'articulation <ft_joint>, publié sur <ns>/tool_wrench
//      (geometry_msgs/WrenchStamped, repère "world" ou repère de l'outil).
//
//  Ce plugin remplace volontairement gazebo_ros2_control pour rester simple,
//  lisible et modifiable par l'étudiant (ex. : ajouter une commande en couple,
//  un modèle de frottement, du bruit capteur, des retards réseau...).
// =============================================================================

#include <algorithm>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/conversions/builtin_interfaces.hpp>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

namespace surgsim
{

struct JointController
{
  std::string name;
  gazebo::physics::JointPtr joint;
  double kp{0.0}, ki{0.0}, kd{0.0};
  double max_effort{1.0};
  double i_clamp{0.0};
  double target_pos{0.0};
  double target_vel{0.0};
  double integral{0.0};
  double last_effort{0.0};
};

class SurgicalArmPlugin : public gazebo::ModelPlugin
{
public:
  SurgicalArmPlugin() = default;
  ~SurgicalArmPlugin() override = default;

  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;
    world_ = model->GetWorld();
    ros_node_ = gazebo_ros::Node::Get(sdf);
    auto logger = ros_node_->get_logger();

    publish_rate_ = sdf->Get<double>("publish_rate", 250.0).first;
    ft_frame_ = sdf->Get<std::string>("ft_frame", "world").first;

    // ---- Articulations asservies -------------------------------------------
    if (!sdf->HasElement("joint_control")) {
      RCLCPP_ERROR(logger, "Aucun <joint_control> défini : plugin inactif.");
      return;
    }
    for (auto el = sdf->GetElement("joint_control"); el; el = el->GetNextElement("joint_control")) {
      JointController jc;
      jc.name = el->Get<std::string>("joint");
      jc.joint = model_->GetJoint(jc.name);
      if (!jc.joint) {
        RCLCPP_ERROR(logger, "Articulation '%s' introuvable dans le modèle.", jc.name.c_str());
        continue;
      }
      jc.kp = el->Get<double>("kp", 0.0).first;
      jc.ki = el->Get<double>("ki", 0.0).first;
      jc.kd = el->Get<double>("kd", 0.0).first;
      jc.max_effort = el->Get<double>("max_effort", 1.0).first;
      jc.i_clamp = el->Get<double>("i_clamp", jc.max_effort).first;
      const double initial = el->Get<double>("initial", 0.0).first;
      jc.joint->SetPosition(0, initial);
      jc.target_pos = initial;
      index_[jc.name] = controllers_.size();
      controllers_.push_back(jc);
      RCLCPP_INFO(logger, "  joint %-12s kp=%.3g ki=%.3g kd=%.3g max=%.3g init=%.3g",
        jc.name.c_str(), jc.kp, jc.ki, jc.kd, jc.max_effort, initial);
    }

    // ---- Capteur d'effort ----------------------------------------------------
    const std::string ft_joint = sdf->Get<std::string>("ft_joint", "").first;
    if (!ft_joint.empty()) {
      ft_joint_ = model_->GetJoint(ft_joint);
      if (!ft_joint_) {
        RCLCPP_WARN(logger, "ft_joint '%s' introuvable : pas de retour d'effort.", ft_joint.c_str());
      }
    }

    // ---- Interfaces ROS 2 ----------------------------------------------------
    joint_state_pub_ = ros_node_->create_publisher<sensor_msgs::msg::JointState>(
      "joint_states", rclcpp::SensorDataQoS());
    wrench_pub_ = ros_node_->create_publisher<geometry_msgs::msg::WrenchStamped>(
      "tool_wrench", rclcpp::SensorDataQoS());
    cmd_sub_ = ros_node_->create_subscription<sensor_msgs::msg::JointState>(
      "joint_commands", rclcpp::QoS(10),
      std::bind(&SurgicalArmPlugin::OnCommand, this, std::placeholders::_1));

    last_update_ = world_->SimTime();
    last_publish_ = world_->SimTime();
    update_conn_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      std::bind(&SurgicalArmPlugin::OnUpdate, this, std::placeholders::_1));

    RCLCPP_INFO(logger, "surgsim_arm_plugin chargé (%zu articulations, F/T sur '%s').",
      controllers_.size(), ft_joint.c_str());
  }

  void Reset() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto & jc : controllers_) {
      jc.integral = 0.0;
    }
    last_update_ = world_->SimTime();
    last_publish_ = world_->SimTime();
  }

private:
  void OnCommand(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (size_t k = 0; k < msg->name.size(); ++k) {
      auto it = index_.find(msg->name[k]);
      if (it == index_.end()) {continue;}
      auto & jc = controllers_[it->second];
      if (k < msg->position.size()) {
        const double lo = jc.joint->LowerLimit(0);
        const double hi = jc.joint->UpperLimit(0);
        jc.target_pos = std::clamp(msg->position[k], lo, hi);
      }
      jc.target_vel = (k < msg->velocity.size()) ? msg->velocity[k] : 0.0;
    }
  }

  void OnUpdate(const gazebo::common::UpdateInfo & info)
  {
    const double dt = (info.simTime - last_update_).Double();
    last_update_ = info.simTime;
    if (dt <= 0.0) {return;}

    {
      std::lock_guard<std::mutex> lock(mutex_);
      // ---- Loi de commande PID articulaire ------------------------------------
      //   tau = kp (q* - q) + kd (dq* - dq) + ki ∫(q* - q) , saturée à ±max_effort
      for (auto & jc : controllers_) {
        const double q = jc.joint->Position(0);
        const double dq = jc.joint->GetVelocity(0);
        const double e = jc.target_pos - q;
        jc.integral = std::clamp(jc.integral + e * dt, -jc.i_clamp, jc.i_clamp);
        double tau = jc.kp * e + jc.kd * (jc.target_vel - dq) + jc.ki * jc.integral;
        tau = std::clamp(tau, -jc.max_effort, jc.max_effort);
        jc.joint->SetForce(0, tau);
        jc.last_effort = tau;
      }
    }

    if ((info.simTime - last_publish_).Double() >= 1.0 / publish_rate_) {
      last_publish_ = info.simTime;
      Publish(info.simTime);
    }
  }

  void Publish(const gazebo::common::Time & stamp)
  {
    const auto ros_stamp = gazebo_ros::Convert<builtin_interfaces::msg::Time>(stamp);

    sensor_msgs::msg::JointState js;
    js.header.stamp = ros_stamp;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (const auto & jc : controllers_) {
        js.name.push_back(jc.name);
        js.position.push_back(jc.joint->Position(0));
        js.velocity.push_back(jc.joint->GetVelocity(0));
        js.effort.push_back(jc.last_effort);
      }
    }
    joint_state_pub_->publish(js);

    if (ft_joint_) {
      // Effort de liaison de l'articulation, exprimé dans le repère du lien enfant.
      // En quasi-statique et sans gravité, il équilibre exactement l'effort de
      // contact environnement -> outil. Convention de signe vérifiée
      // expérimentalement (appui vertical sur le tissu => Fz > 0, force vers le haut).
      // NB : contient aussi les efforts d'inertie de la partie distale (bruit
      // lors des mouvements rapides) -> filtrage passe-bas côté téléopération.
      const gazebo::physics::JointWrench w = ft_joint_->GetForceTorque(0);
      ignition::math::Vector3d f = w.body2Force;
      ignition::math::Vector3d t = w.body2Torque;
      geometry_msgs::msg::WrenchStamped msg;
      msg.header.stamp = ros_stamp;
      if (ft_frame_ == "world") {
        const auto rot = ft_joint_->GetChild()->WorldPose().Rot();
        f = rot.RotateVector(f);
        t = rot.RotateVector(t);
        msg.header.frame_id = "world";
      } else {
        msg.header.frame_id = ft_joint_->GetChild()->GetName();
      }
      msg.wrench.force.x = f.X();
      msg.wrench.force.y = f.Y();
      msg.wrench.force.z = f.Z();
      msg.wrench.torque.x = t.X();
      msg.wrench.torque.y = t.Y();
      msg.wrench.torque.z = t.Z();
      wrench_pub_->publish(msg);
    }
  }

  gazebo::physics::ModelPtr model_;
  gazebo::physics::WorldPtr world_;
  gazebo::physics::JointPtr ft_joint_;
  gazebo_ros::Node::SharedPtr ros_node_;
  gazebo::event::ConnectionPtr update_conn_;

  std::vector<JointController> controllers_;
  std::map<std::string, size_t> index_;
  std::mutex mutex_;

  double publish_rate_{250.0};
  std::string ft_frame_{"world"};
  gazebo::common::Time last_update_;
  gazebo::common::Time last_publish_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr cmd_sub_;
};

GZ_REGISTER_MODEL_PLUGIN(SurgicalArmPlugin)

}  // namespace surgsim
