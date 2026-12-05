# exo_policy

Runs a policy exported from exo-RL-mujoco and publishes its torque on `/policy_torque`. `exo_controller` applies it in POLICY mode, scaled by `blend_ratio` and limited by the controller's safety limits.

It loads the export with the ML repo's own `deploy.controller.DeployController`. That class builds observations and post-processes the network output with the same code used in training, so this node only collects sensors and passes them in.

## Run

```bash
# 1. In exo-RL-mujoco: train, then export
python3 scripts/export_policy.py --run runs/<name> --ckpt latest.pt   # writes runs/<name>/export/

# 2. Launch the sim with the policy
ros2 launch bringup_robot bringup.launch.py hardware_type:=sim \
    ml_repo:=/path/to/exo-RL-mujoco policy_export:=/path/to/exo-RL-mujoco/runs/<name>/export

# 3. In another terminal: e, then 2 (POLICY), then + to raise the blend
ros2 run exo_operator operator
```

Needs the ML repo's Python dependencies (`torch`, `numpy`). See "Known issues" below for the torch version.

## Topics

| Topic | Type | |
|---|---|---|
| `/joint_states` | `sensor_msgs/JointState` | in: exo joint positions and velocities |
| `/imu/pelvis`, `/imu/thigh_l`, `/imu/thigh_r` | `sensor_msgs/Imu` | in: gyro (rad/s) and accelerometer (m/s²) |
| `/trunk_pitch` | `std_msgs/Float64` | in: trunk pitch (rad) |
| `/exo_controller/status` | `exo_msgs/ControllerStatus` | in: resets the policy when POLICY becomes active |
| `/policy_torque` | `sensor_msgs/JointState` | out: `effort` in N·m, + = flexion |

The policy runs at the export's `control_dt` (100 Hz) on the ROS clock, so it follows sim time.

If any input is missing, older than `sensor_timeout`, or not finite, the node stops publishing. `exo_controller` then sees `/policy_torque` go stale and outputs zero torque.

When the controller enters POLICY with the gate ACTIVE, the node resets the policy's observation history and previous action, so each engagement starts like a training episode.

## Parameters

| Name | Default | |
|---|---|---|
| `ml_repo` | — | path to exo-RL-mujoco |
| `export_dir` | — | folder with `policy.pt` and `deploy_config.json` |
| `joints` | left hip, left knee, right hip, right knee | ROS joint names in the policy's order (hip_l, knee_l, hip_r, knee_r) |
| `sensor_timeout` | `0.05` | seconds before an input counts as stale |

## Tests

- `test_sensors.py`: sensor collection, joint reordering, and staleness.
- `test_parity.py`: steps the real env for 300 ticks. Each tick it feeds the sensors through ROS messages into the node and checks that `/policy_torque` equals `DeployController` fed the raw sensors, bit for bit. It is skipped unless both paths are set:

```bash
EXO_ML_REPO=/path/to/exo-RL-mujoco EXO_POLICY_EXPORT=/path/to/export \
    python3 -m pytest src/exo_policy/test
```

## Known issues

- **torch ≥ 2.10 removed TorchScript (`torch.jit`).** exo-RL-mujoco's `export_policy.py` and `DeployController.from_export` both use it, so they need an older torch (2.9 works) until the ML repo moves to `torch.export` or ONNX.
- On the Jetson, TensorRT inference is Roadmap step 6.
