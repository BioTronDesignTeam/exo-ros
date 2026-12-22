# Running exo-ros on the Jetson

> **Status:** written for a Jetson Orin Nano Developer Kit on JetPack 7.2.2 (Jetson Linux 39.2.2), not yet run on a Jetson. Real motors (`hardware_type:=real`) aren't implemented yet, so today the Jetson runs the full stack on mock hardware.

## Why Docker

JetPack 7.2.2 is based on Ubuntu 24.04, the version ROS 2 Jazzy needs, so Jazzy could also be installed directly on the Jetson. We still use Docker: the Jetson gets the same Dockerfile and dependencies as the laptops, and reflashing or updating JetPack doesn't mean setting up ROS again.

The container doesn't need the GPU. The policy is a small network: one onnxruntime call takes about 30 µs on a laptop CPU, against a 10 ms control period. So the container needs no CUDA, TensorRT or NVIDIA container runtime.

## One-time setup

> **Exo team:** our Jetson already has JetPack 7.2.2 installed, so skip step 1 and start at step 2.

1. Install JetPack 7.2.2. If `cat /etc/nv_tegra_release` already shows R39, revision 2.2, skip this step.
   - There is no SD card image for JetPack 7.2 and later. Write the JetPack 7.2.1 ISO to a USB stick, boot from it, and install to the microSD card or NVMe SSD. **This erases the target drive.** Follow NVIDIA's [quick start guide](https://docs.nvidia.com/jetson/orin-nano-devkit/user-guide/latest/quick_start.html).
   - The board needs UEFI firmware 36.x or newer before it can boot the ISO. The quick start guide shows how to check and update it.
   - If the installer asks to update the firmware, press `Y` within 30 seconds, or the install fails later.
   - 7.2.2 has no ISO of its own. Update from 7.2.1 with apt:
     ```bash
     sudo apt update
     sudo apt dist-upgrade
     sudo reboot
     ```
2. Check for Docker and the compose plugin with `docker compose version`. If either is missing, install them:
   ```bash
   curl -fsSL https://get.docker.com | sh
   ```
   Either way, let your user run Docker without `sudo`:
   ```bash
   sudo usermod -aG docker $USER   # then log out and back in
   ```
3. Use the maximum power mode and fixed clocks, for steady loop timing:
   ```bash
   sudo nvpmodel -p --verbose   # list the modes and their IDs
   sudo nvpmodel -m 2           # MAXN_SUPER on the Orin Nano 8GB Super
   sudo nvpmodel -q             # confirm the mode
   sudo jetson_clocks
   ```
   Mode 0 is only 15 W on the Orin Nano 8GB. If MAXN_SUPER isn't listed, the board was flashed without the Super configuration; use the highest mode shown. The power mode survives a reboot, but `jetson_clocks` doesn't, so run it again after each boot.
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

If the laptop runs exo-ros in Docker, the normal `docker-compose.yml` container is not on the host network, so it can't discover the Jetson. On a Linux laptop, start the console with host networking instead:

```bash
docker run --rm -it --network host -e ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} exo-ros:jazzy ros2 run exo_operator operator
```

ROS discovery over Wi-Fi can be unreliable. If the laptop can't see `/exo_controller/status`, connect with Ethernet or check that multicast isn't blocked.

## Checks

```bash
ros2 control list_controllers              # joint_state_broadcaster, exo_controller: active
ros2 topic hz /joint_states                # ~500 Hz (the controller manager rate)
ros2 topic hz /policy_torque               # ~100 Hz with POLICY_EXPORT set and all sensors publishing
```

On mock hardware `/policy_torque` stays silent, even with `POLICY_EXPORT` set. Nothing publishes `/imu/*` or `/trunk_pitch` yet, so `exo_policy` loads the policy, logs `not publishing, sensors missing or stale`, and waits.

The next step on the hardware track (Roadmap 6) is to measure loop jitter and policy latency here under load.

## CAN (for the real hardware interface)

The Orin Nano has one CAN controller but no transceiver. Connect a 3.3 V one, such as the SN65HVD230, to the J17 header on the carrier board: its Rx to `CAN_RX` (pin 1) and its Tx to `CAN_TX` (pin 2). J17 may come without pins soldered on.

Set up CAN on the Jetson itself, not in the container. J17 is set to CAN by default, so just load the drivers and bring up the interface:

```bash
sudo modprobe can
sudo modprobe can_raw
sudo modprobe mttcan
sudo ip link set can0 up type can bitrate 1000000   # match the ODrive's CAN bitrate
ip -details link show can0
```

These commands don't survive a reboot. The container shares the host network, so `can0` is visible inside it. See NVIDIA's [CAN guide](https://docs.nvidia.com/jetson/archives/r39.2.2/DeveloperGuide/HR/ControllerAreaNetworkCan.html) for wiring, pin settings and a loopback test.

The compose file also gives the container real-time scheduling (`SYS_NICE`, `rtprio 99`) for the controller manager. For tighter timing, consider NVIDIA's real-time (PREEMPT_RT) kernel later. It installs from apt, but NVIDIA rates it Developer Preview quality on the Orin Nano. See [Installing Real-Time Kernel](https://docs.nvidia.com/jetson/archives/r39.2.2/DeveloperGuide/SD/Kernel/RealTimeKernel.html).
