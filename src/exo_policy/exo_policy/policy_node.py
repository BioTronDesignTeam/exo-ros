"""Runs an exported exo-RL-mujoco policy: sensors in, /policy_torque out (see README)."""
import os
import sys

import numpy as np
import rclpy
from exo_msgs.msg import ControllerStatus
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64

from exo_policy.sensors import IMUS, SensorCache

GATE_ACTIVE, MODE_POLICY = 0, 2


class PolicyNode(Node):

    def __init__(self, **kwargs):
        super().__init__('exo_policy', **kwargs)
        ml_repo = self.declare_parameter('ml_repo', '').value
        export_dir = self.declare_parameter('export_dir', '').value
        joints = self.declare_parameter(
            'joints', ['left_hip_joint', 'left_knee_joint', 'right_hip_joint',
                       'right_knee_joint']).value  # exo order: hip_l, knee_l, hip_r, knee_r
        max_age = self.declare_parameter('sensor_timeout', 0.05).value
        if not os.path.isdir(ml_repo):
            raise ValueError(f"parameter 'ml_repo' must be the exo-RL-mujoco folder, got '{ml_repo}'")
        if not os.path.isfile(os.path.join(export_dir, 'deploy_config.json')):
            raise ValueError(f"parameter 'export_dir' has no deploy_config.json: '{export_dir}'")

        sys.path.insert(0, ml_repo)
        from deploy.controller import DeployController
        self.ctrl = DeployController.from_export(export_dir)
        self.dt = float(self.ctrl.cfg['control_dt'])
        self.joints = list(joints)
        self.cache = SensorCache(self.joints, max_age)
        self.engaged = False
        self.last_missing = None

        self.pub = self.create_publisher(JointState, '/policy_torque', 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        for k in IMUS:
            self.create_subscription(Imu, f'/imu/{k}', lambda m, k=k: self.on_imu(k, m),
                                     qos_profile_sensor_data)
        self.create_subscription(Float64, '/trunk_pitch', self.on_pitch, qos_profile_sensor_data)
        self.create_subscription(ControllerStatus, '/exo_controller/status', self.on_status, 10)
        self.create_timer(self.dt, self.tick)
        self.get_logger().info(f'policy {export_dir} loaded: {1 / self.dt:.0f} Hz, '
                               f"obs {self.ctrl.cfg['obs_dim']}")

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_joints(self, m: JointState):
        self.cache.joint_states(m.name, m.position, m.velocity, self.now())

    def on_imu(self, name: str, m: Imu):
        g, a = m.angular_velocity, m.linear_acceleration
        self.cache.imu_reading(name, (g.x, g.y, g.z), (a.x, a.y, a.z), self.now())

    def on_pitch(self, m: Float64):
        self.cache.pitch(m.data, self.now())

    def on_status(self, m: ControllerStatus):
        engaged = m.gate == GATE_ACTIVE and m.mode == MODE_POLICY
        if engaged and not self.engaged:
            self.ctrl.reset()  # start clean, like a training episode
            self.get_logger().info('POLICY engaged: policy state reset')
        self.engaged = engaged

    def tick(self):
        missing = self.cache.missing(self.now())
        if missing:
            if missing != self.last_missing:
                self.get_logger().warn(f'not publishing, sensors missing or stale: {missing}')
            self.last_missing = missing
            return  # exo_controller sees /policy_torque go stale and zeros torque
        if self.last_missing:
            self.get_logger().info('sensors OK: publishing /policy_torque')
        self.last_missing = None
        tau = self.ctrl.step({k: np.asarray(v) for k, v in self.cache.as_dict().items()})
        msg = JointState(name=self.joints, effort=[float(t) for t in tau])
        msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = PolicyNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
