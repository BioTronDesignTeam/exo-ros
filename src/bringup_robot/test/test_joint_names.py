"""
Joint names live in three files; this test keeps them in step.

- exo_description/urdf/MkI_FA900_Full_Body_Assembly.urdf (CAD export)
- exo_description/urdf/exo.ros2_control.xacro (<ros2_control> joints)
- bringup_robot/config/controllers.yaml (exo_controller.joints)
"""
import os
import subprocess
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
CONTROLLERS_YAML = os.path.join(HERE, '..', 'config', 'controllers.yaml')


@pytest.fixture(scope='module')
def robot():
    xacro_file = os.path.join(
        get_package_share_directory('exo_description'), 'urdf', 'exo.urdf.xacro')
    urdf = subprocess.run(
        ['xacro', xacro_file, 'hardware_type:=mock'],
        check=True, capture_output=True, text=True).stdout
    return ET.fromstring(urdf)


def actuated_urdf_joints(robot):
    return {j.get('name') for j in robot.findall('joint')
            if j.get('type') in ('revolute', 'prismatic', 'continuous')}


def ros2_control_joints(robot):
    return [j.get('name') for j in robot.findall('ros2_control/joint')]


def test_ros2_control_joints_are_actuated_urdf_joints(robot):
    urdf = actuated_urdf_joints(robot)
    rc = ros2_control_joints(robot)
    assert rc, 'no <ros2_control> joints in the xacro output'
    assert len(rc) == len(set(rc)), f'duplicate ros2_control joints: {rc}'
    assert set(rc) <= urdf, f'not actuated URDF joints: {sorted(set(rc) - urdf)}'


def test_every_actuated_joint_is_controlled(robot):
    missing = actuated_urdf_joints(robot) - set(ros2_control_joints(robot))
    assert not missing, f'actuated URDF joints without <ros2_control>: {sorted(missing)}'


def test_actuated_joints_have_limits(robot):
    for j in robot.findall('joint'):
        if j.get('name') in ros2_control_joints(robot):
            assert j.get('type') == 'revolute', f"{j.get('name')}: exo_controller needs revolute"
            limit = j.find('limit')
            assert limit is not None, f"{j.get('name')}: no <limit>"
            assert float(limit.get('lower')) < float(limit.get('upper'))
            assert float(limit.get('effort')) > 0


def test_exo_controller_joints_match_ros2_control(robot):
    with open(CONTROLLERS_YAML) as f:
        cfg = yaml.safe_load(f)
    joints = cfg['exo_controller']['ros__parameters']['joints']
    assert sorted(joints) == sorted(ros2_control_joints(robot))
    params = cfg['exo_controller']['ros__parameters']
    for key in ('kp', 'kd', 'max_effort'):
        if key in params:
            assert len(params[key]) == len(joints), f'{key} needs one value per joint'
