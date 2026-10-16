#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "exo_controller/safety_core.hpp"

using exo_controller::CommandInput;
using exo_controller::Fault;
using exo_controller::Gate;
using exo_controller::Mode;
using exo_controller::SafetyCore;
using exo_controller::SafetyInputs;
using exo_controller::SafetyParams;

namespace {

constexpr double kDt = 0.002;  // 500 Hz
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

SafetyParams two_joint_params() {
  SafetyParams p;
  p.max_effort = {40.0, 40.0};
  p.position_lower = {-0.25, 0.0};
  p.position_upper = {1.75, 1.75};
  p.kp = {20.0, 20.0};
  p.kd = {1.0, 1.0};
  p.max_effort_rate = 200.0;     // 0.4 N*m per 2 ms step
  p.max_teleop_velocity = 1.0;
  p.command_timeout = 0.1;
  p.intent_timeout = 0.25;
  return p;
}

// Drives a SafetyCore with a mutable scene; each step() is one controller cycle.
class SafetyCoreTest : public ::testing::Test {
protected:
  SafetyCore core{two_joint_params()};
  std::vector<double> q{0.5, 0.5}, qd{0.0, 0.0};
  std::vector<double> teleop{0.0, 0.0}, policy{0.0, 0.0};
  std::vector<double> out{99.0, 99.0};
  SafetyInputs in;

  void SetUp() override {
    in.position = &q;
    in.velocity = &qd;
    in.teleop_velocity = CommandInput{false, 0.0, &teleop};
    in.policy_effort = CommandInput{false, 0.0, &policy};
    in.dt = kDt;
  }

  void intent(bool enable, Mode mode = Mode::IDLE, double blend = 1.0, bool estop = false) {
    in.intent.received = true;
    in.intent.age = 0.0;
    in.intent.enable = enable;
    in.intent.mode = static_cast<uint8_t>(mode);
    in.intent.blend_ratio = blend;
    in.intent.estop = estop;
  }
  void send_policy(std::vector<double> tau) {
    policy = std::move(tau);
    in.policy_effort = CommandInput{true, 0.0, &policy};
  }
  void send_teleop(std::vector<double> v) {
    teleop = std::move(v);
    in.teleop_velocity = CommandInput{true, 0.0, &teleop};
  }
  void step(int n = 1) {
    for (int i = 0; i < n; ++i) {
      core.update(in, out);
    }
  }
  // Arms and enables in the given mode.
  void arm(Mode mode, double blend = 1.0) {
    intent(false, mode, blend);
    step();
    intent(true, mode, blend);
  }
  bool zero() const { return out[0] == 0.0 && out[1] == 0.0; }
};

}  // namespace

// ---------- construction ----------

TEST(SafetyCoreParams, RejectsMismatchedJointVectors) {
  auto p = two_joint_params();
  p.kp = {20.0};
  EXPECT_THROW(SafetyCore{p}, std::invalid_argument);
}

TEST(SafetyCoreParams, RejectsBadValues) {
  auto p = two_joint_params();
  p.position_lower[0] = 2.0;  // lower > upper
  EXPECT_THROW(SafetyCore{p}, std::invalid_argument);
  p = two_joint_params();
  p.max_effort[1] = 0.0;
  EXPECT_THROW(SafetyCore{p}, std::invalid_argument);
  p = two_joint_params();
  p.command_timeout = kNaN;
  EXPECT_THROW(SafetyCore{p}, std::invalid_argument);
  p = two_joint_params();
  p.max_effort.clear();
  p.position_lower.clear();
  p.position_upper.clear();
  p.kp.clear();
  p.kd.clear();
  EXPECT_THROW(SafetyCore{p}, std::invalid_argument);
}

// ---------- arming and gating ----------

TEST_F(SafetyCoreTest, ZeroWithoutAnyIntent) {
  send_policy({10.0, 10.0});
  step();
  EXPECT_TRUE(zero());
  EXPECT_EQ(core.gate(), Gate::INTENT_STALE);
}

TEST_F(SafetyCoreTest, EnableWithoutPriorDisableIsNotArmed) {
  send_policy({10.0, 10.0});
  intent(true, Mode::POLICY);
  step(10);
  EXPECT_TRUE(zero());
  EXPECT_EQ(core.gate(), Gate::NOT_ARMED);
}

TEST_F(SafetyCoreTest, DisableThenEnableArms) {
  send_policy({10.0, -10.0});
  arm(Mode::POLICY);
  step();
  EXPECT_EQ(core.gate(), Gate::ACTIVE);
  EXPECT_GT(out[0], 0.0);
  EXPECT_LT(out[1], 0.0);
}

TEST_F(SafetyCoreTest, DisableGivesImmediateZero) {
  send_policy({10.0, 10.0});
  arm(Mode::POLICY);
  step(100);
  ASSERT_NEAR(out[0], 10.0, 1e-9);
  intent(false, Mode::POLICY);
  step();
  EXPECT_TRUE(zero());
  EXPECT_EQ(core.gate(), Gate::DISABLED);
}

TEST_F(SafetyCoreTest, IdleModeGivesZero) {
  send_policy({10.0, 10.0});
  arm(Mode::IDLE);
  step();
  EXPECT_TRUE(zero());
  EXPECT_EQ(core.gate(), Gate::IDLE);
}

TEST_F(SafetyCoreTest, UnknownModeActsAsIdle) {
  send_policy({10.0, 10.0});
  intent(false);
  step();
  intent(true);
  in.intent.mode = 7;
  step();
  EXPECT_TRUE(zero());
  EXPECT_EQ(core.requested_mode(), Mode::IDLE);
}

TEST_F(SafetyCoreTest, StaleIntentZerosAndRequiresRearm) {
  send_policy({10.0, 10.0});
  arm(Mode::POLICY);
  step(100);
  ASSERT_FALSE(zero());

  in.intent.age = 0.26;  // past intent_timeout
  step();
  EXPECT_TRUE(zero());
  EXPECT_EQ(core.gate(), Gate::INTENT_STALE);

  in.intent.age = 0.0;   // link back, enable still held
  step();
  EXPECT_TRUE(zero());
  EXPECT_EQ(core.gate(), Gate::NOT_ARMED);

  arm(Mode::POLICY);
  step();
  EXPECT_EQ(core.gate(), Gate::ACTIVE);
}

TEST_F(SafetyCoreTest, IntentAtTimeoutIsStillFresh) {
  arm(Mode::IDLE);
  in.intent.age = 0.25;
  step();
  EXPECT_EQ(core.gate(), Gate::IDLE);
}

TEST_F(SafetyCoreTest, StalePolicyCommandZerosImmediately) {
  send_policy({10.0, 10.0});
  arm(Mode::POLICY);
  step(100);
  ASSERT_FALSE(zero());
  in.policy_effort.age = 0.11;
  step();
  EXPECT_TRUE(zero());
  EXPECT_EQ(core.gate(), Gate::COMMAND_STALE);
}

TEST_F(SafetyCoreTest, NeverReceivedCommandIsStale) {
  arm(Mode::POLICY);
  step();
  EXPECT_TRUE(zero());
  EXPECT_EQ(core.gate(), Gate::COMMAND_STALE);
}

TEST_F(SafetyCoreTest, ResetDisarms) {
  send_policy({10.0, 10.0});
  arm(Mode::POLICY);
  step();
  core.reset();
  step();
  EXPECT_TRUE(zero());
  EXPECT_EQ(core.gate(), Gate::NOT_ARMED);
}

// ---------- POLICY shaping ----------

TEST_F(SafetyCoreTest, PolicyTorqueIsScaledByBlend) {
  send_policy({10.0, -8.0});
  arm(Mode::POLICY, 0.5);
  step(200);
  EXPECT_NEAR(out[0], 5.0, 1e-9);
  EXPECT_NEAR(out[1], -4.0, 1e-9);
}

TEST_F(SafetyCoreTest, BlendIsClampedToUnitRange) {
  send_policy({10.0, 10.0});
  arm(Mode::POLICY, 3.0);
  step(200);
  EXPECT_NEAR(out[0], 10.0, 1e-9);

  intent(true, Mode::POLICY, -1.0);
  step(200);
  EXPECT_TRUE(zero());
}

TEST_F(SafetyCoreTest, EffortIsClampedToMaxEffort) {
  send_policy({100.0, -100.0});
  arm(Mode::POLICY);
  step(1000);
  EXPECT_NEAR(out[0], 40.0, 1e-9);
  EXPECT_NEAR(out[1], -40.0, 1e-9);
}

TEST_F(SafetyCoreTest, EffortRiseIsRateLimited) {
  send_policy({40.0, 40.0});
  arm(Mode::POLICY);
  const double step_size = 200.0 * kDt;  // 0.4 N*m
  step();
  EXPECT_NEAR(out[0], step_size, 1e-9);
  step();
  EXPECT_NEAR(out[0], 2 * step_size, 1e-9);
  step(98);
  EXPECT_NEAR(out[0], 40.0, 1e-9);  // 100 steps * 0.4 = 40

  send_policy({-40.0, 40.0});        // reversal is rate limited too
  step();
  EXPECT_NEAR(out[0], 40.0 - step_size, 1e-9);
}

TEST_F(SafetyCoreTest, ZeroDtFreezesOutput) {
  send_policy({10.0, 10.0});
  arm(Mode::POLICY);
  in.dt = 0.0;
  step(10);
  EXPECT_TRUE(zero());  // starts at zero and cannot rise without time passing
  in.dt = kNaN;
  step(10);
  EXPECT_TRUE(zero());
}

// ---------- position limits ----------

TEST_F(SafetyCoreTest, OutwardTorqueAtUpperLimitIsCut) {
  send_policy({10.0, -10.0});
  arm(Mode::POLICY);
  q = {1.75, 0.5};  // joint 0 at upper
  step(100);
  EXPECT_EQ(out[0], 0.0);
  EXPECT_NEAR(out[1], -10.0, 1e-9);

  send_policy({-10.0, -10.0});  // back toward the range is allowed
  step(100);
  EXPECT_NEAR(out[0], -10.0, 1e-9);
}

TEST_F(SafetyCoreTest, OutwardTorquePastLowerLimitIsCut) {
  send_policy({-10.0, -10.0});
  arm(Mode::POLICY);
  q = {-0.3, -0.01};  // both past lower
  step(100);
  EXPECT_TRUE(zero());
  send_policy({10.0, 10.0});
  step(100);
  EXPECT_NEAR(out[0], 10.0, 1e-9);
  EXPECT_NEAR(out[1], 10.0, 1e-9);
}

// ---------- TELEOP ----------

TEST_F(SafetyCoreTest, TeleopStartsHoldingCurrentPosition) {
  q = {0.3, 1.2};
  send_teleop({0.0, 0.0});
  arm(Mode::TELEOP);
  step();
  EXPECT_NEAR(core.teleop_target()[0], 0.3, 1e-12);
  EXPECT_NEAR(core.teleop_target()[1], 1.2, 1e-12);
  EXPECT_TRUE(zero());  // on target and still: PD gives nothing
}

TEST_F(SafetyCoreTest, TeleopIntegratesVelocityIntoTarget) {
  send_teleop({0.5, -0.5});
  arm(Mode::TELEOP);
  step(100);  // 0.2 s
  EXPECT_NEAR(core.teleop_target()[0], 0.5 + 0.1, 1e-9);
  EXPECT_NEAR(core.teleop_target()[1], 0.5 - 0.1, 1e-9);
  // Leg hasn't moved (q fixed): kp*(0.1) + kd*(0.5) = 2.5
  EXPECT_NEAR(out[0], 2.5, 1e-9);
  EXPECT_NEAR(out[1], -2.5, 1e-9);
}

TEST_F(SafetyCoreTest, TeleopVelocityIsClamped) {
  send_teleop({5.0, 0.0});  // max_teleop_velocity is 1.0
  arm(Mode::TELEOP);
  step(100);
  EXPECT_NEAR(core.teleop_target()[0], 0.5 + 0.2, 1e-9);
}

TEST_F(SafetyCoreTest, TeleopTargetStopsAtPositionLimit) {
  send_teleop({1.0, -1.0});
  arm(Mode::TELEOP);
  step(5000);  // 10 s, far past both limits
  EXPECT_NEAR(core.teleop_target()[0], 1.75, 1e-12);
  EXPECT_NEAR(core.teleop_target()[1], 0.0, 1e-12);
  // With the target pinned, the damping term doesn't keep pushing: kp*(1.25) = 25
  EXPECT_NEAR(out[0], 25.0, 1e-9);
  EXPECT_NEAR(out[1], -10.0, 1e-9);
}

TEST_F(SafetyCoreTest, TeleopTargetResetsAfterLeavingTeleop) {
  send_teleop({1.0, 0.0});
  arm(Mode::TELEOP);
  step(100);
  ASSERT_NEAR(core.teleop_target()[0], 0.7, 1e-9);

  intent(true, Mode::IDLE);
  step();
  q = {1.0, 0.5};  // leg moved while idle
  send_teleop({0.0, 0.0});
  intent(true, Mode::TELEOP);
  step();
  EXPECT_NEAR(core.teleop_target()[0], 1.0, 1e-12);  // re-captured, no jump back to 0.7
}

TEST_F(SafetyCoreTest, StaleTeleopZerosAndRecapturesTarget) {
  send_teleop({1.0, 0.0});
  arm(Mode::TELEOP);
  step(100);
  in.teleop_velocity.age = 0.2;
  step();
  EXPECT_TRUE(zero());
  EXPECT_EQ(core.gate(), Gate::COMMAND_STALE);

  q = {0.4, 0.5};
  send_teleop({0.0, 0.0});
  step();
  EXPECT_NEAR(core.teleop_target()[0], 0.4, 1e-12);
}

// ---------- latched faults ----------

TEST_F(SafetyCoreTest, EstopLatchesUntilReleasedAndDisabled) {
  send_policy({10.0, 10.0});
  arm(Mode::POLICY);
  step(100);
  ASSERT_FALSE(zero());

  intent(true, Mode::POLICY, 1.0, /*estop=*/true);
  step();
  EXPECT_TRUE(zero());
  EXPECT_EQ(core.gate(), Gate::FAULT);
  EXPECT_EQ(core.fault(), Fault::ESTOP);

  intent(true, Mode::POLICY);  // estop released, enable still on: stays latched
  step(10);
  EXPECT_TRUE(zero());
  EXPECT_EQ(core.fault(), Fault::ESTOP);

  intent(false, Mode::POLICY);  // disable clears and arms
  step();
  EXPECT_EQ(core.fault(), Fault::NONE);
  EXPECT_EQ(core.gate(), Gate::DISABLED);

  intent(true, Mode::POLICY);
  step();
  EXPECT_EQ(core.gate(), Gate::ACTIVE);
  EXPECT_NEAR(out[0], 200.0 * kDt, 1e-9);  // ramps up from zero again
}

TEST_F(SafetyCoreTest, EstopDoesNotClearInTheSameCycleItLatched) {
  intent(false, Mode::IDLE, 1.0, true);
  step();
  EXPECT_EQ(core.fault(), Fault::ESTOP);
  intent(false, Mode::IDLE);
  step();
  EXPECT_EQ(core.fault(), Fault::NONE);
}

TEST_F(SafetyCoreTest, EstopFromStaleIntentStillLatches) {
  intent(false, Mode::IDLE, 1.0, true);
  in.intent.age = 10.0;
  step();
  EXPECT_EQ(core.fault(), Fault::ESTOP);
}

TEST_F(SafetyCoreTest, EstopCannotClearWhileIntentIsStale) {
  intent(false, Mode::IDLE, 1.0, true);
  step();
  intent(false);
  in.intent.age = 1.0;
  step();
  EXPECT_EQ(core.fault(), Fault::ESTOP);
}

TEST_F(SafetyCoreTest, NanStateLatches) {
  send_policy({10.0, 10.0});
  arm(Mode::POLICY);
  step(10);
  qd[1] = kNaN;
  step();
  EXPECT_TRUE(zero());
  EXPECT_EQ(core.fault(), Fault::NAN_STATE);

  qd[1] = 0.0;  // state recovers, still latched while enabled
  step();
  EXPECT_EQ(core.fault(), Fault::NAN_STATE);

  intent(false, Mode::POLICY);
  step();
  EXPECT_EQ(core.fault(), Fault::NONE);
}

TEST_F(SafetyCoreTest, NanStateCannotClearWhileStillNan) {
  q[0] = std::numeric_limits<double>::infinity();
  intent(false);
  step(5);
  EXPECT_EQ(core.fault(), Fault::NAN_STATE);
}

TEST_F(SafetyCoreTest, NanPolicyCommandLatches) {
  send_policy({10.0, 10.0});
  arm(Mode::POLICY);
  step(10);
  send_policy({kNaN, 10.0});
  step();
  EXPECT_TRUE(zero());
  EXPECT_EQ(core.fault(), Fault::NAN_COMMAND);
}

TEST_F(SafetyCoreTest, NanBlendLatches) {
  send_policy({10.0, 10.0});
  arm(Mode::POLICY, kNaN);
  step();
  EXPECT_TRUE(zero());
  EXPECT_EQ(core.fault(), Fault::NAN_COMMAND);
}

TEST_F(SafetyCoreTest, NanTeleopCommandLatches) {
  send_teleop({0.0, kNaN});
  arm(Mode::TELEOP);
  step();
  EXPECT_TRUE(zero());
  EXPECT_EQ(core.fault(), Fault::NAN_COMMAND);
}

TEST_F(SafetyCoreTest, NanInUnselectedSourceIsIgnored) {
  send_teleop({kNaN, kNaN});
  send_policy({10.0, 10.0});
  arm(Mode::POLICY);
  step();
  EXPECT_EQ(core.fault(), Fault::NONE);
  EXPECT_EQ(core.gate(), Gate::ACTIVE);
}

TEST_F(SafetyCoreTest, FirstFaultReasonIsKept) {
  intent(false, Mode::IDLE, 1.0, true);
  step();
  q[0] = kNaN;
  step();
  EXPECT_EQ(core.fault(), Fault::ESTOP);
}
