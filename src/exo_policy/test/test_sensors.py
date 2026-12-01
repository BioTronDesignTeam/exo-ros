import math

from exo_policy.sensors import IMUS, SensorCache

J = ['left_hip_joint', 'left_knee_joint', 'right_hip_joint', 'right_knee_joint']


def full_cache(now=0.0):
    c = SensorCache(J, max_age=0.05)
    c.joint_states(J, [0.1, 0.2, 0.3, 0.4], [1.0, 2.0, 3.0, 4.0], now)
    c.pitch(0.05, now)
    for k in IMUS:
        c.imu_reading(k, (0.1, 0.2, 0.3), (0.0, 0.0, 9.81), now)
    return c


def test_reorders_joints_by_name():
    c = SensorCache(J, 0.05)
    c.joint_states(list(reversed(J)), [4, 3, 2, 1], [40, 30, 20, 10], 0.0)
    assert c.q == [1, 2, 3, 4] and c.qd == [10, 20, 30, 40]


def test_rejects_missing_joint_or_bad_sizes():
    c = SensorCache(J, 0.05)
    assert not c.joint_states(J[:3], [0, 0, 0], [0, 0, 0], 0.0)
    assert not c.joint_states(J, [0, 0, 0, 0], [0, 0], 0.0)
    assert c.q is None


def test_everything_present_and_fresh():
    c = full_cache()
    assert c.missing(0.04) == []
    s = c.as_dict()
    assert s['q_exo'] == [0.1, 0.2, 0.3, 0.4] and s['trunk_pitch'] == 0.05
    assert s['gyro_pelvis'] == [0.1, 0.2, 0.3] and s['acc_thigh_r'] == [0.0, 0.0, 9.81]


def test_missing_and_stale_sources_are_reported():
    c = SensorCache(J, 0.05)
    assert set(c.missing(0.0)) == {'joints', 'trunk_pitch', 'imu_pelvis', 'imu_thigh_l', 'imu_thigh_r'}
    c = full_cache(now=0.0)
    c.pitch(0.0, 0.1)
    assert 'joints' in c.missing(0.1) and 'trunk_pitch' not in c.missing(0.1)


def test_non_finite_is_reported():
    c = full_cache()
    c.imu_reading('pelvis', (math.nan, 0, 0), (0, 0, 9.81), 0.0)
    assert c.missing(0.0) == ['non-finite value']
