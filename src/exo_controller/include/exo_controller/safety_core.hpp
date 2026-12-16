#ifndef EXO_CONTROLLER__SAFETY_CORE_HPP_
#define EXO_CONTROLLER__SAFETY_CORE_HPP_

#include <cstdint>
#include <vector>

namespace exo_controller {

// values match exo_msgs/Intent and exo_msgs/ControllerStatus constants
enum class Mode : uint8_t { IDLE = 0, TELEOP = 1, POLICY = 2 };

enum class Gate : uint8_t {
  ACTIVE = 0,
  IDLE = 1,
  NOT_ARMED = 2,
  DISABLED = 3,
  INTENT_STALE = 4,
  COMMAND_STALE = 5,
  FAULT = 6,
};

enum class Fault : uint8_t { NONE = 0, ESTOP = 1, NAN_STATE = 2, NAN_COMMAND = 3 };

struct SafetyParams {
  // Per joint
  std::vector<double> max_effort; // N*m
  std::vector<double> position_lower; // rad
  std::vector<double> position_upper; // rad
  std::vector<double> kp; // N*m/rad (TELEOP)
  std::vector<double> kd; // N*m*s/rad (TELEOP)

  double max_effort_rate = 1500.0; // N*m/s
  double max_teleop_velocity = 1.0; // rad/s
  double command_timeout = 0.1; // s, teleop/policy command freshed on this timeout
  double intent_timeout = 0.25; // s, Intent freshness (link watchdog)
};

// A command source as the controller sees it: the latest values and how old they are.
struct CommandInput {
  bool received = false;
  double age = 0.0; // s since it arrived, in controller time
  const std::vector<double> *values = nullptr;  // command values across joints
};

struct IntentInput {
  bool received = false;
  double age = 0.0;
  bool enable = false;
  uint8_t mode = 0;
  double blend_ratio = 0.0;
  bool estop = false;
};

struct SafetyInputs {
  IntentInput intent;
  CommandInput teleop_velocity; // rad/s per joint
  CommandInput policy_effort; // N*m per joint
  const std::vector<double> * position = nullptr; // rad
  const std::vector<double> * velocity = nullptr; // rad/s
  double dt = 0.0; // s since the previous update
};

// Turns operator intent and commands into a torque command with safety limits applied
// the torque command is then sent to joints to move exo
class SafetyCore {
public:
  // Throws std::invalid_argument if per-joint vectors differ in length or values are invalid.
  explicit SafetyCore(SafetyParams params);

  void reset();

  void update(const SafetyInputs & in, std::vector<double> & effort_out);

  std::size_t n_joints() const { return n_; }
  Gate gate() const { return gate_; }
  Fault fault() const { return fault_; }
  Mode requested_mode() const { return mode_; }
  const std::vector<double> & teleop_target() const { return q_ref_; }
  const SafetyParams & params() const { return p_; }

private:
  void output_zero(std::vector<double> & effort_out);
  static bool all_finite(const std::vector<double> * v);

  SafetyParams p_;
  std::size_t n_;

  Gate gate_ = Gate::INTENT_STALE;
  Fault fault_ = Fault::NONE;
  Mode mode_ = Mode::IDLE;
  bool armed_ = false;
  bool teleop_target_valid_ = false;

  std::vector<double> prev_effort_;
  std::vector<double> q_ref_; // TELEOP position target
  std::vector<double> raw_; // scratch
};

}  // namespace exo_controller

#endif  // EXO_CONTROLLER__SAFETY_CORE_HPP_
