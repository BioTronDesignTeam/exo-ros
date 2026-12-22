## Project Overview

This project is a **ROS2 Jazzy-based exoskeleton control framework** for simulation and hardware development.  
It is designed with a **modular robotics architecture** separating description, control, sensing, simulation, and input processing.

---

## Tools & Simulation Used 
- ROS2 Jazzy  
- MuJoCo 3.14.0 (through exo-RL-mujoco)

## Project Packages Break Down
- **exo_description** — Robot description package: URDF model, meshes, RViz config and display launch file.  
- **bringup_robot** — System launch package used to start the full robot stack.  
- **exo_controller** — ros2_control controller: IDLE/TELEOP/POLICY modes behind torque, rate and position limits, command timeouts, NaN checks and a latched e-stop.  
- **exo_msgs** — Custom ROS2 messages for robot intent and state communication.  
- **exo_operator** — keyboard console on the operator's laptop: sends `/intent` (enable, mode, e-stop, blend) and shows the controller status.  
- **exo_policy** — runs an exported exo-RL-mujoco policy: sensors in, `/policy_torque` out.  
- **exo_sim** — `hardware_type:=sim`: runs the exo-RL-mujoco training environment (MyoLeg + exo) as the hardware behind ros2_control.  
- **mujoco_ros2_control** — vendored MuJoCo ros2_control interface (not used: MyoLeg's muscles need exo-RL-mujoco's Python controller, so `exo_sim` runs that env instead).  

## Run with Docker (no ROS 2 install needed)

The only requirement is Docker: [Docker Desktop](https://www.docker.com/products/docker-desktop/) on Windows/macOS (with the WSL 2 backend on Windows), or Docker Engine on Linux. The image is based on `osrf/ros:jazzy-desktop-full` and installs every dependency from the packages' `package.xml` files.

> Clone the repo onto a local disk. Bind mounts from network drives often fail in Docker Desktop.

### 1. Allow GUI windows (RViz, joint sliders)

| Host | One-time setup |
|---|---|
| **Windows 11** (WSLg) | In PowerShell: `$env:X11_SOCKET="/run/desktop/mnt/host/wslg/.X11-unix"` |
| **Linux** | `xhost +local:docker` |
| **macOS** | No X server by default. Use [Foxglove](#visualize-in-the-browser-foxglove) instead, or install XQuartz and set `DISPLAY=host.docker.internal:0` |

### 2. Build and launch

```bash
docker compose up --build
```

The first build downloads the ROS image (~4 GB) and takes several minutes. Later runs start immediately. This launches `bringup_robot/bringup.launch.py`: `robot_state_publisher`, the ros2_control controller manager with mock hardware, `joint_state_broadcaster` (the only `/joint_states` publisher), `exo_controller` (starts with zero torque) and RViz. To operate it, run `ros2 run exo_operator operator` in another terminal. To view the model alone with joint sliders, run `ros2 launch exo_description display.launch.py`.

Open more shells in the running container (ROS is already sourced):

```bash
docker compose exec exo bash
ros2 topic list
ros2 topic echo /joint_states
```

After changing code, rebuild with `docker compose up --build`.

### Run the MuJoCo sim

The image also includes the exo-RL-mujoco simulation (the MyoLeg person wearing the exo), with a clone of that repo at `/opt/exo-RL-mujoco`:

```bash
docker compose --profile sim up --build sim
docker compose exec sim /entrypoint.sh ros2 run exo_operator operator   # in another terminal
```

To run a policy you trained, mount your own exo-RL-mujoco clone over the image's copy and point `POLICY_EXPORT` at the export:

```bash
POLICY_EXPORT=/opt/exo-RL-mujoco/runs/<name>/export \
  docker compose --profile sim run --rm -v ~/exo-RL-mujoco:/opt/exo-RL-mujoco sim
```

Set `RVIZ=true` to open RViz as well. See `src/exo_sim/README.md` and `src/exo_policy/README.md`.

### On the Jetson

See [docs/jetson.md](docs/jetson.md). It covers a lighter arm64 image with no RViz or sim, `docker-compose.jetson.yml`, copying policies over, and CAN setup.

### Visualize in the browser (Foxglove)

If GUI windows don't work on your host, run the Foxglove bridge in the container:

```bash
docker compose exec exo /entrypoint.sh ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```

Then open <https://app.foxglove.dev> and choose **Open connection** → `ws://localhost:8765`.

### Develop in VS Code

Install the **Dev Containers** extension, open this folder and run **Dev Containers: Reopen in Container**. The repo is mounted at `/ws` and built on first start. To rebuild after edits:

```bash
colcon build --symlink-install --packages-skip mujoco_ros2_control
source install/setup.bash
```

### Building with MuJoCo

The Docker setup skips `mujoco_ros2_control`, because the current bringup doesn't use it and it is the slowest package to build. To build it, use the dev container (which mounts the full `src/`) and run `colcon build --symlink-install`. Its dependencies come from `rosdep install --from-paths src --ignore-src -y`.

---

## Native Build Guide
### Prerequisites
- Ubuntu **24.04** (native or WSL 2). ROS 2 Jazzy does not support 22.04.
- ROS 2 Jazzy

### ROS2 Installation
Follow the official ROS2 Jazzy installation guide:  
https://docs.ros.org/en/jazzy/Installation.html  

---

### Install Dependencies
From the project root directory:

```bash
sudo rosdep init   # first time only
rosdep update
rosdep install --from-paths src --ignore-src -y
```

The sim and the policy also need a clone of [exo-RL-mujoco](https://github.com/BioTronDesignTeam/exo-RL-mujoco) and some Python packages:

```bash
git clone https://github.com/BioTronDesignTeam/exo-RL-mujoco.git ~/exo-RL-mujoco
export EXO_ML_REPO=~/exo-RL-mujoco   # add to ~/.bashrc to keep it
pip install --break-system-packages "numpy<2" \
  -r docker/requirements-policy.txt -r docker/requirements-sim.txt
```

### Build the Workspace

```bash
colcon build --packages-skip mujoco_ros2_control   # slow to build and not used by bringup
```

### Source the Workspace
After building, source the setup file:
```bash
source install/setup.bash
```

### Launch

```bash
ros2 launch bringup_robot bringup.launch.py
```