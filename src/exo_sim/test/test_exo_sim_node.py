"""exo_sim_node against test/fake_ml (spring legs holding 0.3 rad: q -> 0.3 + tau / 20)."""
import importlib.util
import os

import numpy as np
import pytest
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState

HERE = os.path.dirname(os.path.abspath(__file__))
FAKE_ML = os.path.join(HERE, 'fake_ml')
J = ['left_hip_joint', 'left_knee_joint', 'right_hip_joint', 'right_knee_joint']

spec = importlib.util.spec_from_file_location(
    'exo_sim_node', os.path.join(HERE, '..', 'scripts', 'exo_sim_node.py'))
sim_mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(sim_mod)


@pytest.fixture
def node():
    cwd = os.getcwd()  # the node chdirs into ml_repo
    rclpy.init()
    n = sim_mod.ExoSimNode(parameter_overrides=[
        Parameter('ml_repo', value=FAKE_ML), Parameter('realtime', value=False)])
    yield n
    n.destroy_node()
    rclpy.shutdown()
    os.chdir(cwd)


def command(names, effort):
    return JointState(name=names, effort=effort)


def test_pipeline_is_pass_through(node):
    p = node.env.pipeline
    assert p.alpha == 0.0
    assert np.all(p.tau_max >= 1e6) and p.rate_limit >= 1e12


def test_command_maps_names_in_any_order(node):
    node.on_command(command(list(reversed(J)), [4.0, 3.0, 2.0, 1.0]))
    assert node.tau.tolist() == [1.0, 2.0, 3.0, 4.0]


def test_command_missing_joint_or_nan_is_ignored(node):
    node.on_command(command(J, [1.0, 1.0, 1.0, 1.0]))
    node.on_command(command(J[:3], [9.0, 9.0, 9.0]))
    node.on_command(command(J, [float('nan'), 0.0, 0.0, 0.0]))
    node.on_command(command(J, [9.0]))  # names and efforts differ in length
    assert node.tau.tolist() == [1.0, 1.0, 1.0, 1.0]


def test_torque_reaches_the_sim_unchanged(node):
    node.on_command(command(J, [10.0, -10.0, 0.0, 0.0]))
    for _ in range(300):  # 3 s
        applied = node.step()
    assert applied.tolist() == [10.0, -10.0, 0.0, 0.0]
    q = node.env.sensors['q_exo']
    assert q[0] == pytest.approx(0.8, abs=0.01)
    assert q[1] == pytest.approx(-0.2, abs=0.01)
    assert q[2] == pytest.approx(0.3, abs=0.01)


def test_sim_time_advances_by_control_dt(node):
    t0 = node.t
    for _ in range(10):
        node.step()
    assert node.t - t0 == pytest.approx(10 * node.env.control_dt)


def test_episode_end_resets_and_restores_pass_through(node):
    node.on_command(command(J, [100.0, 0.0, 0.0, 0.0]))  # pushes past the stand-in's fall limit
    for _ in range(100):
        node.step()
    assert node.episodes > 1
    assert node.env.pipeline.rate_limit >= 1e12  # re-applied after reset() rebuilt it


def test_requires_ml_repo():
    rclpy.init()
    try:
        with pytest.raises(ValueError, match='ml_repo'):
            sim_mod.ExoSimNode()
    finally:
        rclpy.shutdown()
