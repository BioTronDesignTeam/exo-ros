"""Collects the latest ROS sensor messages into the dict exo-RL-mujoco's DeployController reads."""
import math

IMUS = ('pelvis', 'thigh_l', 'thigh_r')


class SensorCache:
    """Latest readings, each with its receive time (s); exo joint order hip_l, knee_l, hip_r, knee_r."""

    def __init__(self, joints, max_age: float):
        self.joints = list(joints)
        self.max_age = max_age
        self.q = self.qd = None
        self.trunk_pitch = None
        self.imu = {}
        self.stamp = {}

    def joint_states(self, names, position, velocity, now: float) -> bool:
        if len(position) != len(names) or len(velocity) != len(names):
            return False
        try:
            idx = [list(names).index(j) for j in self.joints]
        except ValueError:
            return False
        self.q = [float(position[i]) for i in idx]
        self.qd = [float(velocity[i]) for i in idx]
        self.stamp['joints'] = now
        return True

    def imu_reading(self, name: str, gyro, acc, now: float):
        self.imu[name] = ([float(v) for v in gyro], [float(v) for v in acc])
        self.stamp[f'imu_{name}'] = now

    def pitch(self, value: float, now: float):
        self.trunk_pitch = float(value)
        self.stamp['trunk_pitch'] = now

    def missing(self, now: float) -> list:
        """Sources that never arrived, are older than max_age, or aren't finite."""
        keys = ['joints', 'trunk_pitch'] + [f'imu_{k}' for k in IMUS]
        bad = [k for k in keys if k not in self.stamp or now - self.stamp[k] > self.max_age]
        if not bad and not all(math.isfinite(v) for v in self._values()):
            bad.append('non-finite value')
        return bad

    def _values(self):
        yield from self.q
        yield from self.qd
        yield self.trunk_pitch
        for g, a in self.imu.values():
            yield from g
            yield from a

    def as_dict(self) -> dict:
        s = {'q_exo': list(self.q), 'qd_exo': list(self.qd), 'trunk_pitch': self.trunk_pitch}
        for k in IMUS:
            s[f'gyro_{k}'], s[f'acc_{k}'] = list(self.imu[k][0]), list(self.imu[k][1])
        return s
