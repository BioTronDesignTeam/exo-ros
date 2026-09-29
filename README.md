## Project Overview

This project is a **ROS2 Jazzy-based exoskeleton control framework** for simulation and hardware development.  
It is designed with a **modular robotics architecture** separating description, control, sensing, simulation, and input processing.

---

## Tools & Simulation Used 
- ROS2 Jazzy  
- MuJoCo 3.4+  
- NVIDIA Isaac Sim

## Project Packages Break Down
- **exo_description** — Robot description package: URDF model, meshes, RViz config and display launch file.  
- **bringup_robot** — System launch package used to start the full robot stack.  
- **exo_controller** — Main control node that generates motor commands using ros2_control.  
- **exo_msgs** — Custom ROS2 messages for robot intent and state communication.  
- **input_mapper** — Converts raw sensor inputs into high-level user intent commands.  
- **state_estimator** — Fuses sensor data to estimate robot state.  
- **mujoco_ros2_control** — MuJoCo simulation interface for testing control algorithms.  
- **ps_ros2_common** — PlayStation controller ROS2 input interface library.  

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

The first build downloads the ROS image (~4 GB) and takes several minutes. Later runs start immediately. This launches `bringup_robot/bringup.launch.py`: RViz, `robot_state_publisher`, the joint-slider GUI, `input_mapper` and `state_estimator`.

Open more shells in the running container (ROS is already sourced):

```bash
docker compose exec exo bash
ros2 topic list
ros2 topic echo /joint_states
```

After changing code, rebuild with `docker compose up --build`.

### Visualize in the browser (Foxglove)

If GUI windows don't work on your host, run the Foxglove bridge in the container:

```bash
docker compose exec exo ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```

Then open <https://app.foxglove.dev> and choose **Open connection** → `ws://localhost:8765`.

### PlayStation controller

`input_mapper` reads `/joy`. On a **Linux** host, pass the gamepad in and start the joystick driver:

```bash
docker compose -f docker-compose.yml -f docker-compose.joystick.yml up --build
docker compose exec exo ros2 run joy joy_node
```

On Windows and macOS, USB devices can't easily be passed into Docker. You can publish fake input instead:

```bash
docker compose exec exo ros2 topic pub /joy sensor_msgs/msg/Joy "{axes: [0,0.5,0,0,0,0.5], buttons: [0,0,0,0,0,0]}" -r 10
```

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

### Build the Workspace

```bash
colcon build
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