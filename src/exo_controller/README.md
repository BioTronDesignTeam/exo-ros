# exo_controller

A ros2_control controller that turns operator intent and commands into joint effort, and applies safety limits to everything it sends to the hardware. It runs inside the controller manager's real-time loop (500 Hz in `bringup_robot/config/controllers.yaml`). It never runs the policy itself: the policy comes in on a topic.

| Direction | Name | Type |
|---|---|---|
| in | `/intent` | `exo_msgs/Intent` |
| in | `/teleop_cmd` | `sensor_msgs/JointState` (`velocity`, rad/s) |
| in | `/policy_torque` | `sensor_msgs/JointState` (`effort`, N·m) |
| in | `<joint>/position`, `<joint>/velocity` | state interfaces |
| out | `<joint>/effort` | command interfaces |
| out | `/exo_controller/status` | `exo_msgs/ControllerStatus` |

## Modes

The mode comes from `Intent.mode`:

| Mode | Torque |
|---|---|
| `IDLE` | zero |
| `TELEOP` | PD toward a position target: `kp*(q_ref - q) + kd*(v - qd)`. `q_ref` starts at the measured position when TELEOP begins and is integrated from the `/teleop_cmd` velocities `v` (clamped to `max_teleop_velocity`). It stops at the joint limits. |
| `POLICY` | `blend_ratio * /policy_torque`, with `blend_ratio` clamped to 0..1 |

An unknown mode value is treated as `IDLE`.

## Safety rules

The output is zero unless all of the following hold:

1. **No latched fault.** These latch:
   - `Intent.estop = true`, even from an Intent that is now stale
   - a non-finite joint position or velocity
   - a non-finite value in the active mode's command, or a non-finite `blend_ratio` in POLICY

   A latch clears only on a later cycle, and only once a fresh Intent arrives with `estop = false` **and** `enable = false`.
2. **A fresh Intent.** The last one must be newer than `intent_timeout`, so the input side has to publish continuously.
3. **`enable = true`**, and the controller is **armed**. It arms when it sees `enable = false`, and it disarms at activation, when a fault latches, or when the Intent goes stale. An enable that was held the whole time never restarts torque on its own.
4. **A fresh command** for the active mode (`command_timeout`).

Any of these failing gives zero torque at once (not ramped). An active command is then shaped in this order:

1. clamp to ±max effort
2. rate limit: change per cycle ≤ `max_effort_rate * dt`, so torque also ramps up from zero
3. position limits: at or past a joint's lower or upper limit, any torque pushing further out is set to zero, while torque back toward the range is allowed

Message age is measured in controller time from when `update()` first sees a message, not from the header stamp, so it works the same with wall time and sim time.

## Limits and parameters

Position and effort limits come from the URDF (`<limit lower upper effort>`), read from `robot_description`. Parameters (see `bringup_robot/config/controllers.yaml`):

| Parameter | Default | |
|---|---|---|
| `joints` | — (required) | must match the `<ros2_control>` joints; `bringup_robot/test/test_joint_names.py` checks this |
| `kp`, `kd` | — (required) | one value per joint (TELEOP) |
| `max_effort` | URDF | optional, one value per joint; can only tighten the URDF value |
| `max_effort_rate` | 1500 N·m/s | matches the training rate limit; lower it for gentler TELEOP |
| `max_teleop_velocity` | 1.0 rad/s | |
| `command_timeout` | 0.1 s | `/teleop_cmd`, `/policy_torque` |
| `intent_timeout` | 0.25 s | `/intent` |
| `status_rate` | 50 Hz | `0` turns `~/status` off |

`/teleop_cmd` and `/policy_torque` are matched to `joints` by name. If `name` is empty, the values must already be in `joints` order. A message with a missing joint or the wrong number of values is dropped, with a throttled warning.

## Trying it by hand

```bash
ros2 launch bringup_robot bringup.launch.py rviz:=false
ros2 topic echo /exo_controller/status
# arm, then enable POLICY at half blend (Intent must keep coming: -r 50)
ros2 topic pub -r 50 /intent exo_msgs/msg/Intent "{enable: false, mode: 2}"   # Ctrl-C after a moment
ros2 topic pub -r 50 /intent exo_msgs/msg/Intent "{enable: true, mode: 2, blend_ratio: 0.5}" &
ros2 topic pub -r 100 /policy_torque sensor_msgs/msg/JointState \
  "{name: [left_hip_joint, left_knee_joint, right_hip_joint, right_knee_joint], effort: [10, 10, 10, 10]}"
```

With mock hardware nothing moves (`mock_components/GenericSystem` has no dynamics). The commanded effort shows up in `/joint_states` `effort` and in the status message.

## Code layout

- `safety_core.{hpp,cpp}`: all gating, mode and limit logic as plain C++ with no ROS dependencies. `test/test_safety_core.cpp` covers it with gtest (`colcon test --packages-select exo_controller`).
- `exo_controller.{hpp,cpp}`: the ros2_control plugin. It reads parameters and URDF limits, hands messages to the real-time loop through `RealtimeBuffer`, maps interfaces by name, and publishes status. `update()` doesn't allocate. It logs only when the gate or the fault changes.
