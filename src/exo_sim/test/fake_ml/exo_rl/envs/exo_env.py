"""Test stand-in for exo-RL-mujoco's ExoAssistEnv: same interface, spring-damper legs (no MyoLeg)."""
import numpy as np


class _Pipeline:
    def __init__(self):
        self.alpha, self.action_scale = 0.0, np.full(4, 40.0)
        self.tau_max, self.rate_limit, self.directions = np.full(4, 40.0), 1500.0, ["both"] * 4

    def __call__(self, a, q, pitch):
        return np.clip(np.clip(a, -1, 1) * self.action_scale, -self.tau_max, self.tau_max)


class ExoAssistEnv:
    def __init__(self, cfg, seed=None):
        self.control_dt = cfg["sim"]["control_dt"]
        self.frame_skip = int(round(self.control_dt / cfg["sim"]["timestep"]))
        self.dt = cfg["sim"]["timestep"]

    def reset(self, options=None):
        self.pipeline = _Pipeline()          # rebuilt each reset, like the real env
        self.q, self.qd, self.t = np.full(4, 0.3), np.zeros(4), 0.0
        self._sense()
        return None, {}

    def _sense(self):
        z = np.zeros(3)
        self.sensors = {"q_exo": self.q.copy(), "qd_exo": self.qd.copy(), "trunk_pitch": 0.05,
                        **{f"gyro_{k}": z + 0.1 for k in ("pelvis", "thigh_l", "thigh_r")},
                        **{f"acc_{k}": np.array([0, 0, 9.81]) for k in ("pelvis", "thigh_l", "thigh_r")}}

    def step(self, action):
        tau = self.pipeline(np.asarray(action), self.q, 0.0)
        for _ in range(self.frame_skip):     # "person" holds 0.3 rad: spring 20 Nm/rad, damper 2
            qdd = (tau - 20 * (self.q - 0.3) - 2 * self.qd) / 0.5
            self.qd += qdd * self.dt
            self.q += self.qd * self.dt
        self.t += self.control_dt
        self._sense()
        bad = bool(np.any(np.abs(self.q) > 2.5))
        return None, 0.0, bad, False, {"terminated_reason": "fell" if bad else ""}
