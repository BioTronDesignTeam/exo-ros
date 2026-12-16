#include "exo_controller/exo_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "urdf/model.h"

namespace exo_controller {

using controller_interface::CallbackReturn;
using controller_interface::interface_configuration_type;
using controller_interface::InterfaceConfiguration;
using controller_interface::return_type;

namespace {

const char *gate_name(Gate g) {
  switch (g) {
    case Gate::ACTIVE: return "ACTIVE";
    case Gate::IDLE: return "IDLE";
    case Gate::NOT_ARMED: return "NOT_ARMED (send enable=false, then enable=true)";
    case Gate::DISABLED: return "DISABLED";
    case Gate::INTENT_STALE: return "INTENT_STALE";
    case Gate::COMMAND_STALE: return "COMMAND_STALE";
    case Gate::FAULT: return "FAULT";
  }
  return "?";
}

const char *fault_name(Fault f) {
  switch (f) {
    case Fault::NONE: return "NONE";
    case Fault::ESTOP: return "ESTOP";
    case Fault::NAN_STATE: return "NAN_STATE (non-finite joint position/velocity)";
    case Fault::NAN_COMMAND: return "NAN_COMMAND (non-finite teleop/policy command or blend_ratio)";
  }
  return "?";
}

} // namespace

CallbackReturn ExoController::on_init() {
  try {
    auto_declare<std::vector<std::string>>("joints", {});
    auto_declare<std::vector<double>>("kp", {});
    auto_declare<std::vector<double>>("kd", {});
    auto_declare<std::vector<double>>("max_effort", {});
    auto_declare<double>("max_effort_rate", 1500.0);
    auto_declare<double>("max_teleop_velocity", 1.0);
    auto_declare<double>("command_timeout", 0.1);
    auto_declare<double>("intent_timeout", 0.25);
    auto_declare<double>("status_rate", 50.0);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Declaring parameters failed: %s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

InterfaceConfiguration ExoController::command_interface_configuration() const {
  InterfaceConfiguration config{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & j : joints_) {
    config.names.push_back(j + "/effort");
  }
  return config;
}

InterfaceConfiguration ExoController::state_interface_configuration() const {
  InterfaceConfiguration config{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & j : joints_) {
    config.names.push_back(j + "/position");
    config.names.push_back(j + "/velocity");
  }
  return config;
}

bool ExoController::load_limits_from_urdf(SafetyParams & p) {
  const auto & logger = get_node()->get_logger();
  urdf::Model model;
  if (get_robot_description().empty() || !model.initString(get_robot_description())) {
    RCLCPP_ERROR(logger, "Could not parse robot_description; joint limits come from the URDF");
    return false;
  }

  const auto max_effort_param = get_node()->get_parameter("max_effort").as_double_array();
  if (!max_effort_param.empty() && max_effort_param.size() != joints_.size()) {
    RCLCPP_ERROR(logger, "max_effort has %zu values, expected %zu (one per joint) or none",
                 max_effort_param.size(), joints_.size());
    return false;
  }

  for (std::size_t i = 0; i < joints_.size(); ++i) {
    const auto joint = model.getJoint(joints_[i]);
    if (!joint) {
      RCLCPP_ERROR(logger, "Joint '%s' is not in the URDF", joints_[i].c_str());
      return false;
    }

    if ((joint->type != urdf::Joint::REVOLUTE && joint->type != urdf::Joint::PRISMATIC) ||
        !joint->limits) {
      RCLCPP_ERROR(logger, "Joint '%s' must be revolute or prismatic with a <limit>",
                   joints_[i].c_str());
      return false;
    }

    p.position_lower[i] = joint->limits->lower;
    p.position_upper[i] = joint->limits->upper;
    double effort = joint->limits->effort > 0.0 ? joint->limits->effort
                                                : std::numeric_limits<double>::infinity();
    if (!max_effort_param.empty()) {
      effort = std::min(effort, max_effort_param[i]);
    }
    if (!std::isfinite(effort)) {
      RCLCPP_ERROR(logger, "Joint '%s' has no effort limit in the URDF and no max_effort",
                   joints_[i].c_str());
      return false;
    }
    p.max_effort[i] = effort;
  }

  return true;
}

CallbackReturn ExoController::on_configure(const rclcpp_lifecycle::State &) {
  const auto & logger = get_node()->get_logger();
  auto node = get_node();

  joints_ = node->get_parameter("joints").as_string_array();
  const std::size_t n = joints_.size();
  if (n == 0) {
    RCLCPP_ERROR(logger, "Parameter 'joints' is empty");
    return CallbackReturn::ERROR;
  }

  // init safety params
  SafetyParams p;
  p.max_effort.assign(n, 0.0);
  p.position_lower.assign(n, 0.0);
  p.position_upper.assign(n, 0.0);
  p.kp = node->get_parameter("kp").as_double_array();
  p.kd = node->get_parameter("kd").as_double_array();
  p.max_effort_rate = node->get_parameter("max_effort_rate").as_double();
  p.max_teleop_velocity = node->get_parameter("max_teleop_velocity").as_double();
  p.command_timeout = node->get_parameter("command_timeout").as_double();
  p.intent_timeout = node->get_parameter("intent_timeout").as_double();

  // load limits from exo urdf
  if (!load_limits_from_urdf(p)) {
    return CallbackReturn::ERROR;
  }

  // init safety core
  try {
    core_ = std::make_unique<SafetyCore>(p);
  } catch (const std::invalid_argument & e) {
    RCLCPP_ERROR(logger, "%s", e.what());
    return CallbackReturn::ERROR;
  }

  // prints limits read from urdf
  for (std::size_t i = 0; i < n; ++i) {
    RCLCPP_INFO(logger, "%s: position [%.3f, %.3f] rad, effort +-%.1f N*m, kp %.1f, kd %.2f",
                joints_[i].c_str(), p.position_lower[i], p.position_upper[i], p.max_effort[i],
                p.kp[i], p.kd[i]);
  }

  // zero everything initially
  position_.assign(n, 0.0);
  velocity_.assign(n, 0.0);
  effort_.assign(n, 0.0);

  IntentSlot empty_intent;
  intent_buf_.writeFromNonRT(empty_intent);

  JointSlot empty_joints;
  empty_joints.values.assign(n, 0.0);
  teleop_buf_.writeFromNonRT(empty_joints);
  policy_buf_.writeFromNonRT(empty_joints);

  // Topic subscriptions
  intent_sub_ = node->create_subscription<exo_msgs::msg::Intent>(
    "/intent", rclcpp::QoS(10),
    [this](const exo_msgs::msg::Intent::SharedPtr msg) {
      intent_buf_.writeFromNonRT(IntentSlot{*msg, ++intent_seq_});
    });
  teleop_sub_ = node->create_subscription<sensor_msgs::msg::JointState>(
    "/teleop_cmd", rclcpp::QoS(10),
    [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
      JointSlot slot;
      if (to_joint_order(*msg, msg->velocity, "/teleop_cmd (velocity)", slot.values)) {
        slot.seq = ++teleop_seq_;
        teleop_buf_.writeFromNonRT(slot);
      }
    });
  policy_sub_ = node->create_subscription<sensor_msgs::msg::JointState>(
    "/policy_torque", rclcpp::QoS(10),
    [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
      JointSlot slot;
      if (to_joint_order(*msg, msg->effort, "/policy_torque (effort)", slot.values)) {
        slot.seq = ++policy_seq_;
        policy_buf_.writeFromNonRT(slot);
      }
    });

  // Topic publishers
  status_pub_raw_ = node->create_publisher<exo_msgs::msg::ControllerStatus>(
    "~/status", rclcpp::QoS(10));
  status_pub_ = std::make_unique<StatusPublisher>(status_pub_raw_);
  status_msg_.joints = joints_;
  status_msg_.effort.assign(n, 0.0);

  const double status_rate = node->get_parameter("status_rate").as_double();
  const double update_rate = get_update_rate() > 0 ? get_update_rate() : 500.0;
  status_decimation_ = status_rate > 0.0
    ? std::max(1u, static_cast<unsigned int>(std::lround(update_rate / status_rate)))
    : 0u;

  return CallbackReturn::SUCCESS;
}

// reorders incodming JointState message into the controller's own joint order
bool ExoController::to_joint_order(
  const sensor_msgs::msg::JointState &msg, 
  const std::vector<double> &field, 
  const char *topic,
  std::vector<double> & out) const
{
  const auto & logger = get_node()->get_logger();
  auto & clock = *get_node()->get_clock();
  const std::size_t n = joints_.size();
  out.assign(n, 0.0);

  // checks if name exists
  if (msg.name.empty()) {
    if (field.size() != n) {
      RCLCPP_WARN_THROTTLE(logger, clock, 2000,
                           "Ignoring %s: no names and %zu values (expected %zu in joints order)",
                           topic, field.size(), n);
      return false;
    }
    out = field;
    return true;
  }

  // checks if the names and values have the same length
  if (field.size() != msg.name.size()) {
    RCLCPP_WARN_THROTTLE(logger, clock, 2000, "Ignoring %s: %zu names but %zu values", topic,
                         msg.name.size(), field.size());
    return false;
  }

  for (std::size_t i = 0; i < n; ++i) {
    const auto it = std::find(msg.name.begin(), msg.name.end(), joints_[i]);
    if (it == msg.name.end()) {
      RCLCPP_WARN_THROTTLE(logger, clock, 2000, "Ignoring %s: joint '%s' missing", topic,
                           joints_[i].c_str());
      return false;
    }
    out[i] = field[static_cast<std::size_t>(it - msg.name.begin())];
  }

  return true;
}

CallbackReturn ExoController::on_activate(const rclcpp_lifecycle::State &) {
  const auto & logger = get_node()->get_logger();
  const std::size_t n = joints_.size();

  effort_idx_.assign(n, 0);
  position_idx_.assign(n, 0);
  velocity_idx_.assign(n, 0);

  // look interfaces up by name
  auto find = [](const auto & ifaces, const std::string & name, std::size_t & idx) {
    for (std::size_t k = 0; k < ifaces.size(); ++k) {
      if (ifaces[k].get_name() == name) {
        idx = k;
        return true;
      }
    }
    return false;
  };

  for (std::size_t i = 0; i < n; ++i) {
    if (!find(command_interfaces_, joints_[i] + "/effort", effort_idx_[i]) ||
        !find(state_interfaces_, joints_[i] + "/position", position_idx_[i]) ||
        !find(state_interfaces_, joints_[i] + "/velocity", velocity_idx_[i])) {
      RCLCPP_ERROR(logger, "Missing effort command or position/velocity state for '%s'",
                   joints_[i].c_str());
      return CallbackReturn::ERROR;
    }
  }

  core_->reset();
  // messages that arrived before activation are not fresh.
  intent_fresh_.reset(intent_buf_.readFromRT()->seq);
  teleop_fresh_.reset(teleop_buf_.readFromRT()->seq);
  policy_fresh_.reset(policy_buf_.readFromRT()->seq);
  last_gate_ = core_->gate();
  last_fault_ = Fault::NONE;
  zero_commands();

  RCLCPP_INFO(logger, "Active. Torque needs /intent with enable=false, then enable=true.");

  return CallbackReturn::SUCCESS;
}

void ExoController::zero_commands() {
  for (auto & ci : command_interfaces_) {
    (void)ci.set_value(0.0);
  }
}

CallbackReturn ExoController::on_deactivate(const rclcpp_lifecycle::State &) {
  zero_commands();
  return CallbackReturn::SUCCESS;
}

CallbackReturn ExoController::on_cleanup(const rclcpp_lifecycle::State &) {
  intent_sub_.reset();
  teleop_sub_.reset();
  policy_sub_.reset();
  status_pub_.reset();
  status_pub_raw_.reset();
  core_.reset();
  return CallbackReturn::SUCCESS;
}

CallbackReturn ExoController::on_error(const rclcpp_lifecycle::State &) {
  zero_commands();
  return CallbackReturn::SUCCESS;
}

return_type ExoController::update(const rclcpp::Time & time, const rclcpp::Duration & period) {
  const std::size_t n = joints_.size();
  // get pos and vel
  for (std::size_t i = 0; i < n; ++i) {
    if (auto v = state_interfaces_[position_idx_[i]].get_optional()) {
      position_[i] = *v;
    }
    if (auto v = state_interfaces_[velocity_idx_[i]].get_optional()) {
      velocity_[i] = *v;
    }
  }

  const double now = time.seconds();
  const IntentSlot & intent = *intent_buf_.readFromRT();
  const JointSlot & teleop = *teleop_buf_.readFromRT();
  const JointSlot & policy = *policy_buf_.readFromRT();
  intent_fresh_.observe(intent.seq, now);
  teleop_fresh_.observe(teleop.seq, now);
  policy_fresh_.observe(policy.seq, now);

  SafetyInputs in;
  in.intent.received = intent_fresh_.received;
  in.intent.age = intent_fresh_.age(now);
  in.intent.enable = intent.msg.enable;
  in.intent.mode = intent.msg.mode;
  in.intent.blend_ratio = intent.msg.blend_ratio;
  in.intent.estop = intent.msg.estop;
  in.teleop_velocity = {teleop_fresh_.received, teleop_fresh_.age(now), &teleop.values};
  in.policy_effort = {policy_fresh_.received, policy_fresh_.age(now), &policy.values};
  in.position = &position_;
  in.velocity = &velocity_;
  in.dt = period.seconds();

  core_->update(in, effort_);

  for (std::size_t i = 0; i < n; ++i) {
    (void)command_interfaces_[effort_idx_[i]].set_value(effort_[i]);
  }

  // log transitions if changed
  const auto & logger = get_node()->get_logger();
  if (core_->fault() != last_fault_) {
    if (core_->fault() != Fault::NONE) {
      RCLCPP_WARN(logger, "Fault latched: %s. Zero torque until estop=false and enable=false.",
                  fault_name(core_->fault()));
    } else {
      RCLCPP_INFO(logger, "Fault cleared");
    }
    last_fault_ = core_->fault();
  }

  if (core_->gate() != last_gate_) {
    RCLCPP_INFO(logger, "Gate: %s -> %s", gate_name(last_gate_), gate_name(core_->gate()));
    last_gate_ = core_->gate();
  }

  if (status_decimation_ > 0 && ++status_counter_ >= status_decimation_) {
    status_counter_ = 0;
    status_msg_.stamp = time;
    status_msg_.gate = static_cast<uint8_t>(core_->gate());
    status_msg_.fault = static_cast<uint8_t>(core_->fault());
    status_msg_.mode = static_cast<uint8_t>(core_->requested_mode());
    std::copy(effort_.begin(), effort_.end(), status_msg_.effort.begin());
    status_pub_->try_publish(status_msg_);
  }

  return return_type::OK;
}

}  // namespace exo_controller

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(exo_controller::ExoController, controller_interface::ControllerInterface)
