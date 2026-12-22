# exo_sim

The simulated exo for `hardware_type:=sim`. It runs the exo-RL-mujoco training environment (the MyoLeg person with 80 muscles, wearing the exo) as the hardware behind ros2_control. The controllers and the policy talk to it exactly as they will talk to the real exo.

```
exo_controller ──effort──> exo_sim/TopicSystem ──/sim/joint_commands──> exo_sim_node (ExoAssistEnv)
joint_state_broadcaster <── position/velocity/effort <──/sim/joint_states──┘   │
                                                     /imu/*, /trunk_pitch, /clock <┘
```

## Pieces

- **`exo_sim/TopicSystem`** (C++ ros2_control hardware plugin): `read()` takes the latest `sensor_msgs/JointState` from `state_topic`, and `write()` publishes the effort commands on `command_topic`. Joints are matched by name. It contains no simulator code, so anything that speaks these two topics can stand in for the exo.
- **`exo_sim_node`** (Python): wraps `exo_rl.envs.exo_env.ExoAssistEnv`, the same way `deploy/run_hardware.py`'s `SimHardware` does. Each control step (10 ms by default) it:
  1. publishes what the policy saw in training:

     | Topic | Type | Content |
     |---|---|---|
     | `/sim/joint_states` | `sensor_msgs/JointState` | exo joint angle and velocity (+ = flexion, 0 = standing), plus the applied torque |
     | `/imu/pelvis`, `/imu/thigh_l`, `/imu/thigh_r` | `sensor_msgs/Imu` | gyro (rad/s) and accelerometer (m/s²) in the IMU frame; no orientation |
     | `/trunk_pitch` | `std_msgs/Float64` | rad, + = forward lean |
     | `/clock` | `rosgraph_msgs/Clock` | sim time |

  2. steps the env with the latest command from `/sim/joint_commands`, which is zero until one arrives.

  The person keeps performing `task` with its muscles, and the exo torque assists it, as in training. Randomization is off. The env's own torque pipeline is made a pass-through, so the torque from ros2_control is applied unchanged: the limits are `exo_controller`'s job. When an episode ends (fell, lost tracking, unstable), the env resets and the reason is logged.

## Running

With Docker, everything is already in the image; see "Run the MuJoCo sim" in the [main README](../../README.md#run-the-mujoco-sim).

Without Docker, you need a clone of [exo-RL-mujoco](https://github.com/BioTronDesignTeam/exo-RL-mujoco) and its simulation dependencies, installed for the Python that ROS uses. `torch` is not needed for the sim.

```bash
pip install "mujoco==3.14.0" "myo-sim==0.2.3" "gymnasium>=0.29"   # versions from its requirements.txt
ros2 launch bringup_robot bringup.launch.py hardware_type:=sim ml_repo:=/path/to/exo-RL-mujoco
```

On Ubuntu 24.04, `pip` refuses to install into the system Python, so use a virtualenv created with `--system-site-packages` (so it still sees `rclpy`), or add `--break-system-packages`.

| Launch argument | Default | |
|---|---|---|
| `ml_repo` | `$EXO_ML_REPO` | path to exo-RL-mujoco; the node runs from there, because its config paths are relative |
| `task` | `squat` | what the person does: `squat`, `high_knees`, `quick_steps`, `backward_walk`, `walk` |
| `sim_realtime` | `true` | pace at real time; `false` runs as fast as it can |
| `use_sim_time` | `true` with `sim` | everything runs on the sim's `/clock` |

The node logs its speed every 5 s (`sim t=..., 1.00x real time`). If the muscle model can't keep up, sim time simply runs slower. Everything runs on sim time, so the controller and timeouts stay consistent.

**Controller rate in sim:** `/clock` advances in 10 ms steps, so the controller manager runs once per sim step, at 100 Hz rather than the configured 500 Hz. That matches the policy rate and the training's rate limit per step. On the real exo it will run at 500 Hz.

## Tests

`colcon test --packages-select exo_sim` runs `exo_sim_node` against `test/fake_ml`, a stand-in env with exo-RL-mujoco's interface and simple spring-damper legs. The tests check name mapping, that torque reaches the sim unchanged, sim time, and resetting after a fall. They don't load MyoLeg. Running it with the real env needs the dependencies above.

## Not done yet

- **Stale states:** if the sim stops publishing, `TopicSystem` keeps the last state. Under sim time everything stops together, so this is harmless here, but the real hardware interface will need a stale-sensor check.
- **IMU orientation:** the sim publishes trunk pitch separately. On the real exo it will come from an orientation filter on the pelvis IMU (the `state_estimator`).
