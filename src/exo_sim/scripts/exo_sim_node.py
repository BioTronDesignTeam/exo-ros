#!/usr/bin/env python3
"""Runs the exo-RL-mujoco training env as the exo for hardware_type:=sim (see README)."""
import os
import sys
import time

import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64

IMUS = ('pelvis', 'thigh_l', 'thigh_r')
PASS_THROUGH_SCALE = 1000.0  # action = tau / scale; the env multiplies it back
T0 = 1.0                     # sim time starts here: 0 reads as "time not set" in ROS


class ExoSimNode(Node):

    def __init__(self, **kwargs):
        super().__init__('exo_sim', **kwargs)
        ml_repo = self.declare_parameter('ml_repo', '').value
        config = self.declare_parameter('config', 'configs/default.yaml').value
        self.task = self.declare_parameter('task', 'squat').value
        self.realtime = self.declare_parameter('realtime', True).value
        seed = self.declare_parameter('seed', 0).value
        # ROS joint names in exo order: hip_l, knee_l, hip_r, knee_r
        self.joints = list(self.declare_parameter(
            'joints', ['left_hip_joint', 'left_knee_joint', 'right_hip_joint',
                       'right_knee_joint']).value)
        if len(self.joints) != 4:
            raise ValueError("'joints' must list left hip, left knee, right hip, right knee")
        if not ml_repo or not os.path.isdir(ml_repo):
            raise ValueError(f"parameter 'ml_repo' must be the exo-RL-mujoco folder, got '{ml_repo}'")

        # The env's config uses paths relative to the repo root (configs/, data/, assets/).
        os.chdir(ml_repo)
        sys.path.insert(0, ml_repo)
        from exo_rl.envs.exo_env import ExoAssistEnv

        with open(config) as f:
            cfg = yaml.safe_load(f)
        cfg['randomization']['enabled'] = False
        cfg['sim']['episode_seconds'] = 1e9  # run until it fails, not to a training time limit
        self.env = ExoAssistEnv(cfg, seed=int(seed))
        self.dt = self.env.control_dt
        self.t = T0
        self.tau = np.zeros(4)
        self.episodes = 0

        self.state_pub = self.create_publisher(JointState, '/sim/joint_states',
                                               qos_profile_sensor_data)
        self.imu_pubs = {k: self.create_publisher(Imu, f'/imu/{k}', qos_profile_sensor_data)
                         for k in IMUS}
        self.pitch_pub = self.create_publisher(Float64, '/trunk_pitch', qos_profile_sensor_data)
        self.clock_pub = self.create_publisher(Clock, '/clock', QoSProfile(depth=1))
        self.create_subscription(JointState, '/sim/joint_commands', self.on_command,
                                 qos_profile_sensor_data)
        self.reset_env()
        self.get_logger().info(
            f"exo-RL-mujoco env ready: task '{self.task}', {1 / self.dt:.0f} Hz, "
            f"{'real time' if self.realtime else 'as fast as possible'}")

    def reset_env(self):
        self.env.reset(options={'task': self.task, 'nominal': True})
        # reset() rebuilds the pipeline, so make it a pass-through again each time.
        p = self.env.pipeline
        p.alpha, p.action_scale = 0.0, np.full(4, PASS_THROUGH_SCALE)
        p.tau_max, p.rate_limit, p.directions = np.full(4, 1e6), 1e12, ['both'] * 4
        self.episodes += 1

    def on_command(self, msg: JointState):
        if len(msg.effort) != len(msg.name):
            return
        tau = np.zeros(4)
        for i, name in enumerate(self.joints):
            if name not in msg.name:
                return
            tau[i] = msg.effort[msg.name.index(name)]
        if np.all(np.isfinite(tau)):
            self.tau = tau

    def stamp(self):
        sec = int(self.t)
        return sec, int(round((self.t - sec) * 1e9))

    def publish_state(self, applied: np.ndarray):
        s = self.env.sensors
        sec, nsec = self.stamp()
        clock = Clock()
        clock.clock.sec, clock.clock.nanosec = sec, nsec
        self.clock_pub.publish(clock)

        js = JointState()
        js.header.stamp = clock.clock
        js.name = self.joints
        js.position = [float(v) for v in s['q_exo']]
        js.velocity = [float(v) for v in s['qd_exo']]
        js.effort = [float(v) for v in applied]
        self.state_pub.publish(js)

        for k in IMUS:
            imu = Imu()
            imu.header.stamp = clock.clock
            imu.header.frame_id = f'imu_{k}'
            imu.orientation_covariance[0] = -1.0  # no orientation estimate
            g, a = s[f'gyro_{k}'], s[f'acc_{k}']
            imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = map(float, g)
            imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = \
                map(float, a)
            self.imu_pubs[k].publish(imu)
        self.pitch_pub.publish(Float64(data=float(s['trunk_pitch'])))

    def step(self):
        tau = self.tau.copy()
        _, _, terminated, _, info = self.env.step(tau / PASS_THROUGH_SCALE)
        self.t += self.dt
        if terminated:
            self.get_logger().warn(
                f"episode {self.episodes} ended at t={self.t - T0:.2f} s "
                f"({info.get('terminated_reason') or 'terminated'}): resetting")
            self.reset_env()
        return tau

    def run(self):
        applied = np.zeros(4)
        next_tick = time.perf_counter()
        wall0, sim0 = time.perf_counter(), self.t
        last_report = wall0
        while rclpy.ok():
            self.publish_state(applied)
            # Take commands until the next tick (real time) or once (as fast as possible).
            next_tick += self.dt
            while True:
                rclpy.spin_once(self, timeout_sec=0.0)
                remaining = next_tick - time.perf_counter()
                if not self.realtime or remaining <= 0:
                    break
                rclpy.spin_once(self, timeout_sec=min(remaining, 0.002))
            if not self.realtime or time.perf_counter() > next_tick + 0.1:
                next_tick = time.perf_counter()  # don't try to catch up after a slow step
            applied = self.step()
            now = time.perf_counter()
            if now - last_report > 5.0:
                speed = (self.t - sim0) / (now - wall0)
                self.get_logger().info(f'sim t={self.t - T0:.1f} s, {speed:.2f}x real time')
                last_report = now


def main():
    rclpy.init()
    node = ExoSimNode()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
