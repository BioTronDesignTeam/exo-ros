"""Policy node vs DeployController fed directly, on the real env and export (see README)."""
import os
import sys

import numpy as np
import pytest
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64

ML_REPO = os.environ.get('EXO_ML_REPO', '')
EXPORT = os.environ.get('EXO_POLICY_EXPORT', '')
JOINTS = ['left_hip_joint', 'left_knee_joint', 'right_hip_joint', 'right_knee_joint']
STEPS = 300

pytestmark = pytest.mark.skipif(
    not (os.path.isdir(ML_REPO) and os.path.isdir(EXPORT)),
    reason='set EXO_ML_REPO and EXO_POLICY_EXPORT to run')


def make_env():
    import yaml
    os.chdir(ML_REPO)
    sys.path.insert(0, ML_REPO)
    from exo_rl.envs.exo_env import ExoAssistEnv
    with open('configs/default.yaml') as f:
        cfg = yaml.safe_load(f)
    cfg['randomization']['enabled'] = False
    env = ExoAssistEnv(cfg, seed=0)
    env.reset(options={'task': 'squat', 'nominal': True})
    p = env.pipeline  # pass-through, as in exo_sim_node
    p.alpha, p.action_scale = 0.0, np.full(4, 1000.0)
    p.tau_max, p.rate_limit, p.directions = np.full(4, 1e6), 1e12, ['both'] * 4
    return env


def feed(node, s):
    """Send one sensor frame the way exo_sim_node publishes it (joints in reversed order)."""
    node.on_joints(JointState(name=JOINTS[::-1], position=[float(v) for v in s['q_exo'][::-1]],
                              velocity=[float(v) for v in s['qd_exo'][::-1]]))
    for k in ('pelvis', 'thigh_l', 'thigh_r'):
        m = Imu()
        (m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z) = map(float, s[f'gyro_{k}'])
        (m.linear_acceleration.x, m.linear_acceleration.y,
         m.linear_acceleration.z) = map(float, s[f'acc_{k}'])
        node.on_imu(k, m)
    node.on_pitch(Float64(data=float(s['trunk_pitch'])))


def test_node_matches_direct_controller():
    from exo_policy.policy_node import PolicyNode
    rclpy.init()
    try:
        node = PolicyNode(parameter_overrides=[
            Parameter('ml_repo', value=ML_REPO), Parameter('export_dir', value=EXPORT),
            Parameter('sensor_timeout', value=60.0)])
        from deploy.controller import DeployController
        ref = DeployController.from_export(EXPORT)
        env = make_env()
        sent = []
        node.pub.publish = sent.append
        for _ in range(STEPS):
            s = env.sensors
            feed(node, s)
            node.tick()
            tau_ref = ref.step(s)
            assert sent[-1].name == JOINTS
            np.testing.assert_array_equal(np.array(sent[-1].effort), tau_ref)
            env.step(tau_ref / 1000.0)
        assert len(sent) == STEPS
        node.destroy_node()
    finally:
        rclpy.shutdown()
