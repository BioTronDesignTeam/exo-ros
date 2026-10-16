# Operator intent for exo_controller.

uint8 MODE_IDLE=0     # zero torque
uint8 MODE_TELEOP=1   # PD toward targets integrated from /teleop_cmd velocities
uint8 MODE_POLICY=2   # torque = blend_ratio * /policy_torque

bool enable           # torque is allowed only while true (and after re-arming)
uint8 mode            # one of MODE_*; unknown values act as MODE_IDLE
float64 blend_ratio   # 0..1, scales the policy torque in MODE_POLICY; clamped by the controller
bool estop            # true latches the e-stop. To clear: estop=false and enable=false.
