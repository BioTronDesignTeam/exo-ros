#ifndef EXO_SIM__TOPIC_SYSTEM_HPP_
#define EXO_SIM__TOPIC_SYSTEM_HPP_

#include <cstdint>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace exo_sim {

// ros2_control hardware that exchanges joint states and effort commands with a sim over topics.
class TopicSystem : public hardware_interface::SystemInterface {
public:
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override;
  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override;

private:
  struct StateSlot {
    std::vector<double> position, velocity, effort;  // in joints_ order
    uint64_t seq = 0;
  };

  void publish_efforts(const std::vector<double> & effort);

  std::vector<std::string> joints_;
  // Interface names, built once so read()/write() don't allocate.
  std::vector<std::string> pos_if_, vel_if_, eff_state_if_, eff_cmd_if_;
  std::string state_topic_, command_topic_;

  realtime_tools::RealtimeBuffer<StateSlot> state_buf_;
  uint64_t state_seq_ = 0;  // written by the subscription callback only
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr state_sub_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr cmd_pub_raw_;
  std::unique_ptr<realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>> cmd_pub_;
  sensor_msgs::msg::JointState cmd_msg_;
  std::vector<double> effort_cmd_;
  bool warned_no_state_ = false;
};

}  // namespace exo_sim

#endif  // EXO_SIM__TOPIC_SYSTEM_HPP_
