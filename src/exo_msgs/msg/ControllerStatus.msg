# exo_controller state, published on /exo_controller/status.

# Why the output torque is (or is not) being applied.
uint8 GATE_ACTIVE=0          # torque from the selected mode is applied
uint8 GATE_IDLE=1            # enabled, mode is IDLE: zero torque
uint8 GATE_NOT_ARMED=2       # waiting for enable=false before enable=true is accepted
uint8 GATE_DISABLED=3        # enable=false
uint8 GATE_INTENT_STALE=4    # no Intent within intent_timeout (or none yet)
uint8 GATE_COMMAND_STALE=5   # the selected mode's command is older than command_timeout
uint8 GATE_FAULT=6           # latched fault, see fault

uint8 FAULT_NONE=0
uint8 FAULT_ESTOP=1          # Intent.estop was set
uint8 FAULT_NAN_STATE=2      # non-finite joint position or velocity
uint8 FAULT_NAN_COMMAND=3    # non-finite teleop velocity, policy torque or blend_ratio

builtin_interfaces/Time stamp
uint8 gate
uint8 fault
uint8 mode                   # Intent.MODE_* requested by the latest Intent
string[] joints
float64[] effort             # commanded effort (N*m), same order as joints
