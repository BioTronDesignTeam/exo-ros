#ifndef EXO_CONTROLLER__EXO_CONTROLLER_HPP_
#define EXO_CONTROLLER__EXO_CONTROLLER_HPP_

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "exo_controller/safety_core.hpp"
#include "exo_msgs/msg/controller_status.hpp"
#include "exo_msgs/msg/intent.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace exo_controller {

/*
A custom ros2_control controller that turns /intent, /teleop_cmd and /policy_torque into 
effort (torque) commands through SafetyCore (modes, limits, timeouts, e-stop).

See README.md for topics, parameters and the safety rules. 
*/
class ExoController : public controller_interface::ControllerInterface {
public:
  ExoController() = default;

  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_error(const rclcpp_lifecycle::State &) override;
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  // What a subscriber hands to the real-time loop. seq increases with every message,
  // so update() can tell a new message from the one it already saw and measure age
  // in controller time (works the same with wall time and sim time).
  struct IntentSlot {
    exo_msgs::msg::Intent msg;
    uint64_t seq = 0;
  };

  struct JointSlot {
    std::vector<double> values;
    uint64_t seq = 0;
  };

  // RT-side bookkeeping for one source.
  struct Freshness {
    uint64_t last_seq = 0;
    bool received = false;
    double last_rx = 0.0; // controller time (s) when the latest message was first read

    double age(double now) const { 
      return now - last_rx;
    }

    void observe(uint64_t seq, double now) {
      if (seq != last_seq) {
        last_seq = seq;
        received = true;
        last_rx = now;
      }
    }

    void reset(uint64_t seq) {
      last_seq = seq;
      received = false;
    }
  };

  /*
    Copies the selected field of a JointState into joints_ order. 
    Returns false with logs, if a joint is missing or the sizes are wrong.
    Empty names means the field is already in joints_ order.
  */
  bool to_joint_order(
    const sensor_msgs::msg::JointState & msg, const std::vector<double> & field,
    const char * topic, std::vector<double> & out) const;

  bool load_limits_from_urdf(SafetyParams & p);

  void zero_commands();

  std::vector<std::string> joints_;
  std::unique_ptr<SafetyCore> core_;

  // Indices into command_interfaces_ / state_interfaces_ (per joint)
  std::vector<std::size_t> effort_idx_, position_idx_, velocity_idx_;

  realtime_tools::RealtimeBuffer<IntentSlot> intent_buf_;
  realtime_tools::RealtimeBuffer<JointSlot> teleop_buf_;
  realtime_tools::RealtimeBuffer<JointSlot> policy_buf_;
  uint64_t intent_seq_ = 0, teleop_seq_ = 0, policy_seq_ = 0; // written by callbacks only
  Freshness intent_fresh_, teleop_fresh_, policy_fresh_;

  rclcpp::Subscription<exo_msgs::msg::Intent>::SharedPtr intent_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr teleop_sub_, policy_sub_;

  using StatusPublisher = realtime_tools::RealtimePublisher<exo_msgs::msg::ControllerStatus>;
  rclcpp::Publisher<exo_msgs::msg::ControllerStatus>::SharedPtr status_pub_raw_;
  std::unique_ptr<StatusPublisher> status_pub_;
  exo_msgs::msg::ControllerStatus status_msg_;
  unsigned int status_decimation_ = 10;
  unsigned int status_counter_ = 0;

  std::vector<double> position_, velocity_, effort_;
  Gate last_gate_ = Gate::INTENT_STALE;
  Fault last_fault_ = Fault::NONE;
};

}  // namespace exo_controller

#endif  // EXO_CONTROLLER__EXO_CONTROLLER_HPP_
