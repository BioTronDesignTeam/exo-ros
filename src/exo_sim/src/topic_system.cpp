#include "exo_sim/topic_system.hpp"

#include <algorithm>

#include "hardware_interface/types/hardware_interface_type_values.hpp"

namespace exo_sim {

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

namespace {

std::string param_or(const hardware_interface::HardwareInfo & info, const std::string & key,
                     const std::string & fallback) {
  const auto it = info.hardware_parameters.find(key);
  return it == info.hardware_parameters.end() ? fallback : it->second;
}

bool has_interface(const std::vector<hardware_interface::InterfaceInfo> & ifaces,
                   const std::string & name) {
  return std::any_of(ifaces.begin(), ifaces.end(),
                     [&](const auto & i) { return i.name == name; });
}

}  // namespace

CallbackReturn TopicSystem::on_init(const hardware_interface::HardwareComponentInterfaceParams & params) {
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  const auto & info = get_hardware_info();
  for (const auto & j : info.joints) {
    if (j.command_interfaces.size() != 1 ||
        j.command_interfaces[0].name != hardware_interface::HW_IF_EFFORT ||
        !has_interface(j.state_interfaces, hardware_interface::HW_IF_POSITION) ||
        !has_interface(j.state_interfaces, hardware_interface::HW_IF_VELOCITY) ||
        !has_interface(j.state_interfaces, hardware_interface::HW_IF_EFFORT)) {
      RCLCPP_ERROR(get_logger(),
                   "Joint '%s' needs exactly an effort command and position, velocity, effort states",
                   j.name.c_str());
      return CallbackReturn::ERROR;
    }
    joints_.push_back(j.name);
    pos_if_.push_back(j.name + "/" + hardware_interface::HW_IF_POSITION);
    vel_if_.push_back(j.name + "/" + hardware_interface::HW_IF_VELOCITY);
    eff_state_if_.push_back(j.name + "/" + hardware_interface::HW_IF_EFFORT);
    eff_cmd_if_.push_back(j.name + "/" + hardware_interface::HW_IF_EFFORT);
  }
  state_topic_ = param_or(info, "state_topic", "/sim/joint_states");
  command_topic_ = param_or(info, "command_topic", "/sim/joint_commands");
  effort_cmd_.assign(joints_.size(), 0.0);
  return CallbackReturn::SUCCESS;
}

CallbackReturn TopicSystem::on_configure(const rclcpp_lifecycle::State &) {
  auto node = get_node();
  const std::size_t n = joints_.size();

  StateSlot empty;
  empty.position.assign(n, 0.0);
  empty.velocity.assign(n, 0.0);
  empty.effort.assign(n, 0.0);
  state_buf_.writeFromNonRT(empty);

  // Runs on the controller manager's executor, outside read()/write().
  state_sub_ = node->create_subscription<sensor_msgs::msg::JointState>(
    state_topic_, rclcpp::SensorDataQoS(),
    [this, n](const sensor_msgs::msg::JointState::SharedPtr msg) {
      StateSlot slot;
      slot.position.assign(n, 0.0);
      slot.velocity.assign(n, 0.0);
      slot.effort.assign(n, 0.0);
      for (std::size_t i = 0; i < n; ++i) {
        const auto it = std::find(msg->name.begin(), msg->name.end(), joints_[i]);
        if (it == msg->name.end()) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                               "Ignoring %s: joint '%s' missing", state_topic_.c_str(),
                               joints_[i].c_str());
          return;
        }
        const auto k = static_cast<std::size_t>(it - msg->name.begin());
        if (k >= msg->position.size()) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                               "Ignoring %s: no position for '%s'", state_topic_.c_str(),
                               joints_[i].c_str());
          return;
        }
        slot.position[i] = msg->position[k];
        slot.velocity[i] = k < msg->velocity.size() ? msg->velocity[k] : 0.0;
        slot.effort[i] = k < msg->effort.size() ? msg->effort[k] : 0.0;
      }
      slot.seq = ++state_seq_;
      state_buf_.writeFromNonRT(slot);
    });

  cmd_pub_raw_ = node->create_publisher<sensor_msgs::msg::JointState>(
    command_topic_, rclcpp::SensorDataQoS());
  cmd_pub_ = std::make_unique<realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>>(
    cmd_pub_raw_);
  cmd_msg_.name = joints_;
  cmd_msg_.effort.assign(n, 0.0);

  RCLCPP_INFO(get_logger(), "Sim hardware: states from %s, effort commands to %s",
              state_topic_.c_str(), command_topic_.c_str());
  return CallbackReturn::SUCCESS;
}

void TopicSystem::publish_efforts(const std::vector<double> & effort) {
  cmd_msg_.header.stamp = get_clock()->now();
  std::copy(effort.begin(), effort.end(), cmd_msg_.effort.begin());
  cmd_pub_->try_publish(cmd_msg_);
}

CallbackReturn TopicSystem::on_activate(const rclcpp_lifecycle::State &) {
  std::fill(effort_cmd_.begin(), effort_cmd_.end(), 0.0);
  for (const auto & name : eff_cmd_if_) {
    set_command(name, 0.0);
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn TopicSystem::on_deactivate(const rclcpp_lifecycle::State &) {
  std::fill(effort_cmd_.begin(), effort_cmd_.end(), 0.0);
  if (cmd_pub_) {
    publish_efforts(effort_cmd_);  // leave the sim with zero torque
  }
  return CallbackReturn::SUCCESS;
}

return_type TopicSystem::read(const rclcpp::Time &, const rclcpp::Duration &) {
  const StateSlot & s = *state_buf_.readFromRT();
  if (s.seq == 0 && !warned_no_state_) {
    RCLCPP_WARN(get_logger(), "No state on %s yet: is the sim running?", state_topic_.c_str());
    warned_no_state_ = true;
  }
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    set_state(pos_if_[i], s.position[i]);
    set_state(vel_if_[i], s.velocity[i]);
    set_state(eff_state_if_[i], s.effort[i]);
  }
  return return_type::OK;
}

return_type TopicSystem::write(const rclcpp::Time &, const rclcpp::Duration &) {
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    effort_cmd_[i] = get_command<double>(eff_cmd_if_[i]);
  }
  publish_efforts(effort_cmd_);
  return return_type::OK;
}

}  // namespace exo_sim

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(exo_sim::TopicSystem, hardware_interface::SystemInterface)
