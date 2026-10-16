#include "input_mapper/input_mapper.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

namespace input_mapper {

using exo_msgs::msg::Intent;

// Defaults follow the SDL GameController layout used by the Jazzy `joy` node
// (PS4/PS5 shown): buttons 0 Cross, 1 Circle, 2 Square, 3 Triangle, 6 Options/Start,
// 9 L1, 10 R1; axes 1 left stick Y, 3 right stick Y. Override per device in YAML.
InputMapper::InputMapper(const rclcpp::NodeOptions & options) : Node("input_mapper", options) {
  joints_ = declare_parameter<std::vector<std::string>>(
    "joints", {"left_hip_joint", "left_knee_joint", "right_hip_joint", "right_knee_joint"});
  axis_left_y_ = declare_parameter<int>("axis_left_y", 1);
  axis_right_y_ = declare_parameter<int>("axis_right_y", 3);
  button_left_knee_ = declare_parameter<int>("button_left_knee", 9);    // hold: left stick -> knee
  button_right_knee_ = declare_parameter<int>("button_right_knee", 10); // hold: right stick -> knee
  button_enable_ = declare_parameter<int>("button_enable", 6);  // press: toggle enable
  button_estop_ = declare_parameter<int>("button_estop", 1);    // press: e-stop
  button_mode_ = declare_parameter<int>("button_mode", 3);      // press: IDLE -> TELEOP -> POLICY
  deadzone_ = declare_parameter<double>("deadzone", 0.1);
  max_velocity_ = declare_parameter<double>("max_velocity", 0.5);  // rad/s at full stick
  // Read every cycle, so `ros2 param set /input_mapper blend_ratio 0.3` works live.
  declare_parameter<double>("blend_ratio", 0.0);
  const double rate = declare_parameter<double>("publish_rate", 50.0);
  joy_timeout_ = rclcpp::Duration::from_seconds(declare_parameter<double>("joy_timeout", 0.5));
  estop_hold_ = rclcpp::Duration::from_seconds(declare_parameter<double>("estop_hold", 0.5));

  if (joints_.size() != 4) {
    throw std::invalid_argument(
      "input_mapper: 'joints' must list left_hip, left_knee, right_hip, right_knee");
  }
  if (rate <= 0.0) {
    throw std::invalid_argument("input_mapper: publish_rate must be > 0");
  }

  last_joy_time_ = now();
  estop_until_ = now();

  intent_pub_ = create_publisher<Intent>("/intent", rclcpp::QoS(10));
  teleop_pub_ = create_publisher<sensor_msgs::msg::JointState>(
    "/teleop_cmd", rclcpp::QoS(10));
  joy_sub_ = create_subscription<sensor_msgs::msg::Joy>(
    "/joy", rclcpp::QoS(10),
    [this](const sensor_msgs::msg::Joy::SharedPtr msg) { on_joy(*msg); });
  timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / rate), [this]() { on_timer(); });
}

bool InputMapper::button(const sensor_msgs::msg::Joy & msg, int index) const {
  return index >= 0 && static_cast<std::size_t>(index) < msg.buttons.size() &&
         msg.buttons[static_cast<std::size_t>(index)] != 0;
}

double InputMapper::axis(const sensor_msgs::msg::Joy & msg, int index) const {
  if (index < 0 || static_cast<std::size_t>(index) >= msg.axes.size()) {
    return 0.0;
  }
  const double v = msg.axes[static_cast<std::size_t>(index)];
  return std::isfinite(v) ? std::clamp(v, -1.0, 1.0) : 0.0;
}

bool InputMapper::rising(const sensor_msgs::msg::Joy & msg, int index) const {
  const bool was = index >= 0 && static_cast<std::size_t>(index) < prev_buttons_.size() &&
                   prev_buttons_[static_cast<std::size_t>(index)] != 0;
  return button(msg, index) && !was;
}

void InputMapper::on_joy(const sensor_msgs::msg::Joy & msg) {
  const int max_button = std::max({button_left_knee_, button_right_knee_, button_enable_,
                                   button_estop_, button_mode_});
  const int max_axis = std::max(axis_left_y_, axis_right_y_);
  if (!warned_layout_ && (static_cast<int>(msg.buttons.size()) <= max_button ||
                          static_cast<int>(msg.axes.size()) <= max_axis)) {
    RCLCPP_WARN(get_logger(),
                "/joy has %zu buttons and %zu axes, fewer than the configured indices need; "
                "missing ones read as released/centered. Check the button_*/axis_* parameters.",
                msg.buttons.size(), msg.axes.size());
    warned_layout_ = true;
  }

  if (button(msg, button_estop_)) {
    if (rising(msg, button_estop_)) {
      RCLCPP_WARN(get_logger(), "E-stop pressed: enable off");
    }
    // Hold estop for at least estop_hold so a quick tap can't fall between publishes.
    estop_until_ = now() + estop_hold_;
    enabled_ = false;
  } else if (rising(msg, button_enable_)) {
    enabled_ = !enabled_;
    RCLCPP_INFO(get_logger(), "Enable %s", enabled_ ? "ON" : "OFF");
  }
  if (rising(msg, button_mode_)) {
    mode_ = static_cast<uint8_t>((mode_ + 1) % 3);
    static const char * names[] = {"IDLE", "TELEOP", "POLICY"};
    RCLCPP_INFO(get_logger(), "Mode %s", names[mode_]);
  }

  prev_buttons_ = msg.buttons;
  last_joy_ = msg;
  have_joy_ = true;
  last_joy_time_ = now();
}

void InputMapper::on_timer() {
  const auto t = now();
  const bool joy_alive = have_joy_ && (t - last_joy_time_) <= joy_timeout_;
  if (!joy_alive && enabled_) {
    RCLCPP_WARN(get_logger(), "No /joy for %.2f s: enable off", joy_timeout_.seconds());
    enabled_ = false;
  }

  Intent intent;
  intent.enable = enabled_;
  intent.mode = mode_;
  intent.blend_ratio = std::clamp(get_parameter("blend_ratio").as_double(), 0.0, 1.0);
  intent.estop = t < estop_until_ || (joy_alive && button(last_joy_, button_estop_));
  intent_pub_->publish(intent);

  auto stick = [this](double v) {
    return std::abs(v) <= deadzone_ ? 0.0 : v * max_velocity_;
  };
  double left = 0.0, right = 0.0;
  bool left_knee = false, right_knee = false;
  if (joy_alive) {
    left = stick(axis(last_joy_, axis_left_y_));
    right = stick(axis(last_joy_, axis_right_y_));
    left_knee = button(last_joy_, button_left_knee_);
    right_knee = button(last_joy_, button_right_knee_);
  }

  sensor_msgs::msg::JointState cmd;
  cmd.header.stamp = t;
  cmd.name = joints_;
  cmd.velocity = {
    left_knee ? 0.0 : left,     // left hip
    left_knee ? left : 0.0,     // left knee
    right_knee ? 0.0 : right,   // right hip
    right_knee ? right : 0.0,   // right knee
  };
  teleop_pub_->publish(cmd);
}

}  // namespace input_mapper

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(input_mapper::InputMapper)
