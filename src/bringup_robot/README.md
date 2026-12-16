# Bringup Robot package — System Launch & Configuration

### Overview
`bringup_robot` is the **system orchestration package** responsible for starting and configuring the complete robot stack.  
It serves as the **entry point for launching the full exoskeleton system**, ensuring all required nodes, controllers, and configurations are initialized together.

---

### Responsibilities

This package coordinates the startup of the robot by:

- Launching all required ROS2 nodes
- Initializing controllers and subsystems
- Loading configuration parameters
- Starting simulation or visualization environments when needed

Instead of launching multiple components manually, this package provides a **single launch command** to bring the entire system online.

---

### What It Starts

`launch/bringup.launch.py` starts:

1. `robot_state_publisher`, which publishes `/robot_description` (built from `exo_description/urdf/exo.urdf.xacro`) and TF.
2. `ros2_control_node`, the controller manager, configured by `config/controllers.yaml` (500 Hz).
3. `joint_state_broadcaster`, the only publisher of `/joint_states`.
4. `exo_controller`, which starts with zero torque and needs `/intent` to enable (see `exo_controller/README.md`).
5. `exo_policy`, if `policy_export` is set (see `exo_policy/README.md`).
6. RViz, unless `rviz:=false` is passed.

The ros2_control hardware is chosen with `hardware_type`:
- `mock` (`mock_components/GenericSystem`): the joints hold their initial position and there is no physics.
- `sim`: the exo-RL-mujoco training environment (the MyoLeg person wearing the exo) through `exo_sim`. It also starts `exo_sim_node` and turns on sim time. See `exo_sim/README.md`.
- `real` (motor drivers) will be added later.

---

### Running the Full System

```bash
ros2 launch bringup_robot bringup.launch.py                 # mock hardware + RViz
ros2 launch bringup_robot bringup.launch.py rviz:=false     # headless
ros2 launch bringup_robot bringup.launch.py hardware_type:=sim ml_repo:=/path/to/exo-RL-mujoco
ros2 launch bringup_robot bringup.launch.py hardware_type:=sim ml_repo:=/path/to/exo-RL-mujoco \
    policy_export:=/path/to/exo-RL-mujoco/runs/<name>/export   # + the policy
```

| Argument | Default | Meaning |
|---|---|---|
| `hardware_type` | `mock` | ros2_control hardware: `mock` or `sim` |
| `rviz` | `true` | Start RViz |
| `use_sim_time` | `true` for `sim`, else `false` | Use `/clock` from the simulator |
| `ml_repo` | `$EXO_ML_REPO` | path to exo-RL-mujoco, for `sim` and `policy_export` (the Docker image sets `EXO_ML_REPO`) |
| `task` | `squat` | `sim` only: what the simulated person does |
| `sim_realtime` | `true` | `sim` only: pace at real time, or run flat out |
| `policy_export` | — | Exported policy folder; starts `exo_policy` (also needs `ml_repo`) |

To operate it (enable, mode, e-stop), run `ros2 run exo_operator operator` in its own terminal; see `exo_operator/README.md`.

To view the model by itself with joint sliders (no ros2_control), run `ros2 launch exo_description display.launch.py`.

Check that it's running:

```bash
ros2 control list_controllers          # joint_state_broadcaster and exo_controller ... active
ros2 control list_hardware_interfaces  # 4 effort commands; position, velocity and effort states
```

On a machine without real-time scheduling, the controller manager logs `Could not enable FIFO RT scheduling` and occasional `Overrun detected` warnings. Both are expected in a container or VM.

`colcon test --packages-select bringup_robot` runs `test/test_joint_names.py`, which checks that the URDF, the `<ros2_control>` block and `config/controllers.yaml` list the same joints.