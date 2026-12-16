# Running exo-ros on the Jetson

> **Status:** written for JetPack 6, not yet run on a Jetson. Real motors (`hardware_type:=real`) aren't implemented yet, so today the Jetson runs the full stack on mock hardware.

## Why Docker

ROS 2 Jazzy needs Ubuntu 24.04, while JetPack 6 is Ubuntu 22.04. So the Jetson keeps JetPack 6, and exo-ros runs in a Jazzy container on top of it.

The container doesn't need the GPU. The policy is a small network: one onnxruntime call takes about 30 µs on a CPU, against a 10 ms control period. So the container needs no CUDA or TensorRT, which are the hard parts of running a 24.04 container on a 22.04 Jetson.

## One-time setup

1. Flash JetPack 6 (Ubuntu 22.04).
2. Install Docker with the compose plugin, if it isn't installed already:
   ```bash
   curl -fsSL https://get.docker.com | sh
   sudo usermod -aG docker $USER   # then log out and back in
   ```
3. Use the maximum power mode and fixed clocks, for steady loop timing:
   ```bash
   sudo nvpmodel -m 0
   sudo jetson_clocks
   ```
4. Clone exo-ros and build the image on the Jetson. The base image `ros:jazzy-ros-base` is multi-arch, so this builds for arm64. The first build takes a while.
   ```bash
   git clone https://github.com/BioTronDesignTeam/exo-ros.git && cd exo-ros
   docker compose -f docker-compose.jetson.yml build
   ```

This image is lighter than the laptop one: it has no RViz and no MuJoCo sim. It still includes a clone of exo-RL-mujoco at `/opt/exo-RL-mujoco`, because `exo_policy` uses that repo's `deploy/` code to build observations.

## Copy a policy over

Export the policy in exo-RL-mujoco (see that repo's `docs/commands.md`), then copy the export folder into `policies/`:

```bash
scp -r ~/exo-RL-mujoco/runs/<name>/export jetson:~/exo-ros/policies/<name>
```

`policies/` is mounted read-only at `/policies` in the container and is git-ignored.

## Run

```bash
POLICY_EXPORT=/policies/<name> docker compose -f docker-compose.jetson.yml up -d
docker compose -f docker-compose.jetson.yml logs -f        # follow the output
docker compose -f docker-compose.jetson.yml exec exo bash  # a shell with ROS sourced
```

Leave `POLICY_EXPORT` unset to run without a policy. The container restarts automatically after a reboot until you `down` it.

The container uses the host network. So the operator's laptop, on the same network and the same `ROS_DOMAIN_ID`, sees its topics and can run the console:

```bash
ros2 run exo_operator operator
```

ROS discovery over Wi-Fi can be unreliable. If the laptop can't see `/exo_controller/status`, connect with Ethernet or check that multicast isn't blocked.

## Checks

```bash
ros2 control list_controllers              # joint_state_broadcaster, exo_controller: active
ros2 topic hz /joint_states                # ~500 Hz (the controller manager rate)
ros2 topic hz /policy_torque               # ~100 Hz with POLICY_EXPORT set
```

The next step on the hardware track (Roadmap 6) is to measure loop jitter and policy latency here under load.

## CAN (for the real hardware interface)

The container shares the host network, so CAN interfaces set up on the Jetson are visible inside it:

```bash
sudo ip link set can0 up type can bitrate 1000000   # match the ODrive's CAN bitrate
ip -details link show can0
```

The compose file also gives the container real-time scheduling (`SYS_NICE`, `rtprio 99`) for the controller manager. For tighter timing, consider a real-time (PREEMPT_RT) kernel later.
