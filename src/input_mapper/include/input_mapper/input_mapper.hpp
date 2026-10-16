#ifndef INPUT_MAPPER__INPUT_MAPPER_HPP_
#define INPUT_MAPPER__INPUT_MAPPER_HPP_

#include <string>
#include <vector>

#include "exo_msgs/msg/intent.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/joy.hpp"

namespace input_mapper {

// Maps a gamepad (/joy) to /intent and /teleop_cmd for exo_controller.
// Both are published on a timer (publish_rate) so the controller's timeouts see a
// steady stream; if /joy goes quiet for joy_timeout, enable drops to false.
class InputMapper : public rclcpp::Node {
public:
  explicit InputMapper(const rclcpp::NodeOptions & options);

private:
  void on_joy(const sensor_msgs::msg::Joy & msg);
  void on_timer();
  bool button(const sensor_msgs::msg::Joy & msg, int index) const;
  double axis(const sensor_msgs::msg::Joy & msg, int index) const;
  bool rising(const sensor_msgs::msg::Joy & msg, int index) const;  // pressed since last /joy

  // Parameters
  std::vector<std::string> joints_;  // left_hip, left_knee, right_hip, right_knee
  int axis_left_y_, axis_right_y_;
  int button_left_knee_, button_right_knee_;
  int button_enable_, button_estop_, button_mode_;
  double deadzone_, max_velocity_;
  rclcpp::Duration joy_timeout_{0, 0};
  rclcpp::Duration estop_hold_{0, 0};

  // State
  sensor_msgs::msg::Joy last_joy_;
  bool have_joy_ = false;
  rclcpp::Time last_joy_time_;
  std::vector<int> prev_buttons_;
  bool enabled_ = false;
  uint8_t mode_ = exo_msgs::msg::Intent::MODE_IDLE;
  rclcpp::Time estop_until_;
  bool warned_layout_ = false;

  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::Publisher<exo_msgs::msg::Intent>::SharedPtr intent_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr teleop_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace input_mapper

#endif  // INPUT_MAPPER__INPUT_MAPPER_HPP_
