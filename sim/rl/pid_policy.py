"""The hand-tuned firmware controller (PID on tilt + speed loop) as a 'policy' for the same env,
so PPO and PID can be compared on identical scenarios."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import biped_sim as B  # noqa: E402


class PIDPolicy:
    def __init__(self, env, gains=None):
        self.env = env.unwrapped
        g = dict(B.DEFAULT, **(gains or {}))
        self.kp, self.ki, self.kd, self.trim, self.kv, self.kvi = (g[k] for k in ("kp", "ki", "kd", "trim", "kv", "kvi"))
        self.reset()

    def reset(self):
        self.angle_i = self.speed_i = self.speed_est = 0.0
        self.out = 0.0

    def predict(self, obs, deterministic=True):
        e = self.env
        dt = 1.0 / e.policy_hz
        self.speed_est += (self.out - self.speed_est) * (dt / 0.3)
        speed_err = e.cmd_now - self.speed_est
        self.speed_i = float(np.clip(self.speed_i + self.kvi * speed_err * dt, -6, 6))
        target = float(np.clip(self.trim + self.kv * speed_err + self.speed_i, self.trim - 10, self.trim + 10))
        err = e.pitch - target
        self.angle_i = float(np.clip(self.angle_i + err * dt, -1 / self.ki, 1 / self.ki))
        self.out = float(np.clip(self.kp * err + self.ki * self.angle_i + self.kd * e.rate, -1, 1))
        return np.array([self.out], dtype=np.float32), None
