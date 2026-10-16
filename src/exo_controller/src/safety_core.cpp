#include "exo_controller/safety_core.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace exo_controller {

namespace {

void require(bool ok, const std::string & what) {
  if (!ok) {
    throw std::invalid_argument("SafetyParams: " + what);
  }
}

bool positive_finite(double v) { 
  return std::isfinite(v) && v > 0.0; 
}

Mode to_mode(uint8_t m) {
  switch (m) {
    case static_cast<uint8_t>(Mode::TELEOP): return Mode::TELEOP;
    case static_cast<uint8_t>(Mode::POLICY): return Mode::POLICY;
    default: return Mode::IDLE;
  }
}

}  // namespace

SafetyCore::SafetyCore(SafetyParams params) : p_(std::move(params)), n_(p_.max_effort.size()) {
  // check if safety limit params are well formed
  require(n_ > 0, "no joints");
  require(p_.position_lower.size() == n_ && p_.position_upper.size() == n_ &&
          p_.kp.size() == n_ && p_.kd.size() == n_,
          "per-joint vectors must all have " + std::to_string(n_) + " elements");
  for (std::size_t j = 0; j < n_; ++j) {
    require(positive_finite(p_.max_effort[j]), "max_effort must be > 0");
    require(std::isfinite(p_.position_lower[j]) && std::isfinite(p_.position_upper[j]) &&
            p_.position_lower[j] < p_.position_upper[j],
            "position limits must be finite with lower < upper");
    require(std::isfinite(p_.kp[j]) && p_.kp[j] >= 0.0, "kp must be >= 0");
    require(std::isfinite(p_.kd[j]) && p_.kd[j] >= 0.0, "kd must be >= 0");
  }
  require(positive_finite(p_.max_effort_rate), "max_effort_rate must be > 0");
  require(positive_finite(p_.max_teleop_velocity), "max_teleop_velocity must be > 0");
  require(positive_finite(p_.command_timeout), "command_timeout must be > 0");
  require(positive_finite(p_.intent_timeout), "intent_timeout must be > 0");

  prev_effort_.assign(n_, 0.0);
  q_ref_.assign(n_, 0.0);
  raw_.assign(n_, 0.0);
  reset();
}

void SafetyCore::reset() {
  std::fill(prev_effort_.begin(), prev_effort_.end(), 0.0);
  gate_ = Gate::INTENT_STALE;
  fault_ = Fault::NONE;
  mode_ = Mode::IDLE;
  armed_ = false;
  teleop_target_valid_ = false;
}

// checks if every number in a list is a real (no NaN, infinity)
bool SafetyCore::all_finite(const std::vector<double> *v) {
  if (v == nullptr) {
    return false;
  }
  return std::all_of(v->begin(), v->end(), [](double x) { return std::isfinite(x); });
}

// set output torque to zero
void SafetyCore::output_zero(std::vector<double> & effort_out) {
  std::fill(effort_out.begin(), effort_out.end(), 0.0);
  std::fill(prev_effort_.begin(), prev_effort_.end(), 0.0);
  teleop_target_valid_ = false;
}

void SafetyCore::update(const SafetyInputs & in, std::vector<double> & effort_out) {
  const double dt = (std::isfinite(in.dt) && in.dt > 0.0) ? in.dt : 0.0;
  const auto & it = in.intent;
  const bool intent_fresh = it.received && it.age <= p_.intent_timeout;
  mode_ = intent_fresh ? to_mode(it.mode) : Mode::IDLE;

  // check if the command is recent
  auto fresh = [this](const CommandInput & c) {
    return c.received && c.age <= p_.command_timeout && c.values != nullptr &&
           c.values->size() == n_;
  };

  // 1. latch new faults:

  // check if pos and vel are real numbers.
  // if state_ok = false, they are either NaN or infinite, which are unusable
  const bool state_ok = all_finite(in.position) && all_finite(in.velocity) &&
                        in.position->size() == n_ && in.velocity->size() == n_;

  Fault new_fault = Fault::NONE;
  if (it.received && it.estop) {
    // Estop
    new_fault = Fault::ESTOP;
  } else if (!state_ok) {
    // sensor value invalid
    new_fault = Fault::NAN_STATE;
  } else if (intent_fresh && it.enable) {
    // bad command: the torque from policy or teleop is NaN or infinite
    const bool bad_cmd =
      (mode_ == Mode::POLICY &&
       (!std::isfinite(it.blend_ratio) ||
        (fresh(in.policy_effort) && !all_finite(in.policy_effort.values)))) ||
      (mode_ == Mode::TELEOP && fresh(in.teleop_velocity) &&
       !all_finite(in.teleop_velocity.values));
    if (bad_cmd) {
      new_fault = Fault::NAN_COMMAND;
    }
  }

  const bool latched_now = new_fault != Fault::NONE && fault_ == Fault::NONE;
  if (latched_now) {
    // update fault if being latched
    fault_ = new_fault;
  }

  // 2. a latched fault clears on a later cycle, with estop released and enable off.
  if (fault_ != Fault::NONE) {
    const bool can_clear = !latched_now && intent_fresh && !it.estop && !it.enable && state_ok;
    if (!can_clear) {
      // latch cannot be cleared
      gate_ = Gate::FAULT;
      armed_ = false;
      output_zero(effort_out);
      return;
    }
    // clears latch
    fault_ = Fault::NONE;
  }

  // 3. Intent gating:
  if (!intent_fresh) {
    // if no intent arrives until timeout, zero torques
    gate_ = Gate::INTENT_STALE;
    armed_ = false;
    output_zero(effort_out);
    return;
  }
  if (!it.enable) {
    // zero torque on disable
    gate_ = Gate::DISABLED;
    armed_ = true;
    output_zero(effort_out);
    return;
  }
  if (!armed_) {
    // just a safety logic that checks if controller has been switched from off to on properly
    // if no switch happened, just zero torque in case (don't rely on a leftover enable)
    gate_ = Gate::NOT_ARMED;
    output_zero(effort_out);
    return;
  }

  // 4. compute torque for output, depending on control mode 
  const auto & q = *in.position;
  const auto & qd = *in.velocity;
  switch (mode_) {
    case Mode::IDLE:
      // on idle, just zero torque
      gate_ = Gate::IDLE;
      output_zero(effort_out);
      return;

    // on teleop mode
    case Mode::TELEOP: {
      if (!fresh(in.teleop_velocity)) {
        // zero torque on a stale command
        gate_ = Gate::COMMAND_STALE;
        output_zero(effort_out);
        return;
      }

      if (!teleop_target_valid_) {
        for (std::size_t j = 0; j < n_; ++j) {
          // make sure target pos is within safety limits
          q_ref_[j] = std::clamp(q[j], p_.position_lower[j], p_.position_upper[j]);
        }
        teleop_target_valid_ = true;
      }

      const auto & v_cmd = *in.teleop_velocity.values;
      for (std::size_t j = 0; j < n_; ++j) {
        double v = std::clamp(v_cmd[j], -p_.max_teleop_velocity, p_.max_teleop_velocity);

        // update target pos = old target + speed * t
        const double next = q_ref_[j] + v * dt;

        q_ref_[j] = std::clamp(next, p_.position_lower[j], p_.position_upper[j]);

        if (q_ref_[j] != next) {
          // target pos got clamped at the limit
          // set vel to zero so the damper term (kd * v) does not keep pushing motion toward the limit
          v = 0.0;
        }

        // compute output torque with PD controller:
        // torque = kp * (target pos - actual pos) + kd * (target vel - actual vel)
        raw_[j] = p_.kp[j] * (q_ref_[j] - q[j]) + p_.kd[j] * (v - qd[j]);
      }
      break;
    }

    // on policy mode (torque output from ML)
    case Mode::POLICY: {
      if (!fresh(in.policy_effort)) {
        // zero torque on stale command
        gate_ = Gate::COMMAND_STALE;
        output_zero(effort_out);
        return;
      }

      teleop_target_valid_ = false;
      const double blend = std::clamp(it.blend_ratio, 0.0, 1.0);
      const auto & tau = *in.policy_effort.values;
      for (std::size_t j = 0; j < n_; ++j) {
        raw_[j] = blend * tau[j];
      }
      break;
    }
  }

  // 5. clamp with safety limits
  const double step = p_.max_effort_rate * dt; // max torque change allowed per cycle
  for (std::size_t j = 0; j < n_; ++j) {
    // clamp torque within safety limits
    double e = std::clamp(raw_[j], -p_.max_effort[j], p_.max_effort[j]);
    // make sure torque is changed at the limited rate
    e = std::clamp(e, prev_effort_[j] - step, prev_effort_[j] + step);

    if ((q[j] >= p_.position_upper[j] && e > 0.0) || (q[j] <= p_.position_lower[j] && e < 0.0)) {
      // dont sent torque if the joint is going toward its limit (dangerous!!!)
      e = 0.0;
    }
    effort_out[j] = e;
    prev_effort_[j] = e;
  }
  gate_ = Gate::ACTIVE;
}

}  // namespace exo_controller
