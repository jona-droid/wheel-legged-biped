"""
Gymnasium environment: the wheel-legged biped learns to BALANCE and DRIVE with its wheels.

Same MuJoCo model as ../biped_sim.py (closed five-bar legs, MG996R servos, weak N20 motor model).
The legs are held at a fixed height by the servos (like firmware stages 4-5); the policy only
drives the wheels.

What the policy sees is only what the real robot can measure (it has NO wheel encoders):
    tilt estimate (complementary filter, deg)   tilt rate (gyro, deg/s)
    the wheel command it sent (low-pass = speed estimate, like the firmware)
    the speed command from the joystick         the leg height
    the last 3 steps of tilt / tilt rate / action (so it can feel trends and its own delay)
Action: one number in [-1, 1] = wheel command for both wheels (same scale as the firmware's PWM).

Every episode is randomised (domain randomisation) so the policy also works on the real robot:
leg height 75-140 mm, motor strength x0.6-1.4, battery off-centre +-6 mm, 1-3 ticks control delay,
gyro bias, sensor noise, starting tilt +-6 deg, random pushes, random speed commands.
"""
import math
import os
import sys

import gymnasium as gym
import mujoco
import numpy as np
from gymnasium import spaces

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import biped_sim as B  # noqa: E402

POLICY_HZ = 100                       # policy runs at 100 Hz (firmware loop is 200 Hz)
EP_SECONDS = 10.0
HIST = 3
DEPTHS = (0.075, 0.090, 0.110, 0.125, 0.140)   # leg heights we pre-build models for


class BipedBalanceEnv(gym.Env):
    metadata = {"render_modes": ["human"], "render_fps": 50}

    def __init__(self, render_mode=None, randomize=True, fixed=None, seed=None, speed=1.0, policy_hz=POLICY_HZ):
        """fixed: dict to pin parts of the randomisation for evaluation, e.g.
        dict(depth=0.110, motor=1.0, com=0.0, latency=2, pushes=[(3.0, 1.2)], cmd=lambda t: 0.0)."""
        super().__init__()
        self.render_mode = render_mode
        self.randomize = randomize
        self.fixed = fixed or {}
        self.speed = speed
        self.policy_hz = policy_hz
        self._models = {}
        self.viewer = None
        n_obs = 5 + 3 * HIST
        self.observation_space = spaces.Box(-10.0, 10.0, shape=(n_obs,), dtype=np.float32)
        self.action_space = spaces.Box(-1.0, 1.0, shape=(1,), dtype=np.float32)
        self._init_seed = seed

    # ------------------------------------------------------------------ helpers
    def _model(self, depth):
        if depth not in self._models:
            self._models[depth] = B.build_model(depth)
        return self._models[depth]

    def _pick(self, key, sampler):
        return self.fixed[key] if key in self.fixed else sampler()

    def _sense(self):
        gyro = self.d.sensor("gyro").data.copy()
        acc = self.d.sensor("accel").data.copy()
        gyro += self.rng.normal(0, 0.5 * math.pi / 180, 3) + self.gyro_bias
        acc += self.rng.normal(0, 0.3, 3)
        acc_pitch = math.degrees(math.atan2(-acc[1], acc[2]))
        rate = -math.degrees(gyro[0])
        return acc_pitch, rate

    def _true_pitch(self):
        R = self.d.xmat[self.body].reshape(3, 3)
        return math.degrees(math.atan2(R[1, 2], R[2, 2]))

    def _fwd_speed(self):
        R = self.d.xmat[self.body].reshape(3, 3)
        fwd = np.array([R[0, 1], R[1, 1], 0.0])
        fwd /= np.linalg.norm(fwd) + 1e-9
        return float(np.dot(self.d.qvel[0:3], fwd))

    def _obs(self):
        o = [self.pitch / 30.0, self.rate / 200.0, self.speed_est * 3.0, self.cmd_now * 3.0,
             (self.depth - 0.110) / 0.035]
        for k in range(HIST):
            p, r, a = self.hist[-1 - k]
            o += [p / 30.0, r / 200.0, a]
        return np.clip(np.array(o, dtype=np.float32), -10, 10)

    # ------------------------------------------------------------------ gym API
    def reset(self, *, seed=None, options=None):
        if seed is None and self._init_seed is not None:
            seed, self._init_seed = self._init_seed, None
        super().reset(seed=seed)
        self.rng = r = self.np_random
        self.depth = self._pick("depth", lambda: float(r.choice(DEPTHS)) if self.randomize else 0.110)
        self.motor = self._pick("motor", lambda: r.uniform(0.6, 1.4) if self.randomize else 1.0)
        com = self._pick("com", lambda: r.uniform(-0.006, 0.006) if self.randomize else 0.0)
        self.latency = int(self._pick("latency", lambda: r.integers(1, 4) if self.randomize else 2))
        tilt0 = self._pick("tilt", lambda: r.uniform(-6, 6) if self.randomize else 2.0)
        self.gyro_bias = (r.normal(0, 0.5, 3) if self.randomize else np.full(3, 0.3)) * math.pi / 180

        self.m = self._model(self.depth)
        B.apply_com(self.m, com)
        for j in ("L_wheel", "R_wheel"):
            jid = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, j)
            self.m.dof_frictionloss[self.m.jnt_dofadr[jid]] = B.DEADBAND * B.STALL_TORQUE * self.motor * 0.9
        self.d = mujoco.MjData(self.m)
        B.set_pose(self.m, self.d, self.depth)
        q = np.zeros(4)
        mujoco.mju_axisAngle2Quat(q, np.array([-1.0, 0, 0]), math.radians(tilt0))
        self.d.qpos[3:7] = q
        qf, _, qr, _ = B.leg_pose(self.depth)
        for side in ("R", "L"):
            self.d.actuator(f"{side}_hipF").ctrl[0] = qf
            self.d.actuator(f"{side}_hipR").ctrl[0] = qr
        mujoco.mj_forward(self.m, self.d)
        self.body = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, "chassis")
        self.steps_per_tick = int(round(1 / (B.LOOP_HZ * self.m.opt.timestep)))
        self.ticks_per_step = B.LOOP_HZ // self.policy_hz

        # pushes: list of (time, force N, +-), speed command schedule
        if "pushes" in self.fixed:
            self.pushes = self.fixed["pushes"]
        elif self.randomize:
            self.pushes = [(r.uniform(1.0, EP_SECONDS - 1), r.choice([-1, 1]) * r.uniform(0.4, 1.6))
                           for _ in range(r.integers(0, 3))]
        else:
            self.pushes = []
        if "cmd" in self.fixed:
            self.cmd_fn = self.fixed["cmd"]
        else:
            segs, t = [], 0.0
            while t < EP_SECONDS:
                dur = r.uniform(1.5, 4.0)
                val = 0.0 if r.random() < 0.4 else r.uniform(-0.35, 0.35)
                segs.append((t, val)); t += dur
            self.cmd_fn = lambda tt, s=segs: [v for (t0, v) in s if t0 <= tt][-1]

        self.t = 0.0
        self.cmd_now = 0.0
        self.speed_est = 0.0
        self.queue = [0.0] * (self.latency + 1)
        self.u = 0.0
        acc_pitch, rate = self._sense()
        # the firmware averages the accelerometer at start-up; the first raw sample here is
        # disturbed by the closed leg loops settling, so start the filter at the true tilt (+ error)
        self.pitch, self.rate = tilt0 + self.rng.normal(0, 1.0), rate
        self.last_a = 0.0
        self.hist = [(self.pitch, self.rate, 0.0)] * HIST
        self.wall0 = None
        if self.render_mode == "human" and self.viewer is None:
            from mujoco import viewer as mjviewer
            self.viewer = mjviewer.launch_passive(self.m, self.d)
        return self._obs(), {}

    def step(self, action):
        a = float(np.clip(action[0], -1, 1))
        dt = 1.0 / B.LOOP_HZ
        for _ in range(self.ticks_per_step):
            # sensors + complementary filter (same as the firmware)
            acc_pitch, rate = self._sense()
            self.pitch = 0.98 * (self.pitch + rate * dt) + 0.02 * acc_pitch
            self.rate = rate
            want = self.cmd_fn(self.t)
            self.cmd_now += float(np.clip(want - self.cmd_now, -0.6 * dt, 0.6 * dt))
            self.speed_est += (a - self.speed_est) * (dt / 0.3)
            self.queue.append(a)
            self.u = self.queue.pop(0)
            for _ in range(self.steps_per_tick):
                cmd_w = B.deadband_comp(self.u)
                for side in ("R", "L"):
                    w = self.d.joint(f"{side}_wheel").qvel[0]
                    self.d.actuator(f"{side}_wheel").ctrl[0] = B.STALL_TORQUE * self.motor * (cmd_w - w / B.NO_LOAD_SPEED)
                self.d.xfrc_applied[self.body] = 0
                for (pt, f) in self.pushes:
                    if pt <= self.t < pt + 0.1:
                        self.d.xfrc_applied[self.body][1] = f
                mujoco.mj_step(self.m, self.d)
                self.t += self.m.opt.timestep
        self.hist.append((self.pitch, self.rate, a)); self.hist = self.hist[-HIST:]

        true_pitch = self._true_pitch()
        v = self._fwd_speed()
        v_want = self.cmd_now * B.NO_LOAD_SPEED * B.WHEEL_R
        fell = abs(true_pitch) > 40 or self.d.qpos[2] < 0.06
        # every term is >= 0 while it stays up, so staying up always pays more than falling
        reward = (0.5                                                   # alive
                  + 0.5 * math.exp(-(true_pitch / 10.0) ** 2)           # upright
                  + 1.0 * math.exp(-((v - v_want) / 0.15) ** 2)         # follow the speed command
                  - 0.1 * min((a - self.last_a) ** 2 * 25, 1.0))        # smooth commands (motor/battery friendly)
        if fell:
            reward -= 10.0
        self.last_a = a
        truncated = self.t >= EP_SECONDS
        if self.viewer is not None:
            if not self.viewer.is_running():
                truncated = True
            self.viewer.sync()
            import time
            if self.wall0 is None:
                self.wall0 = time.perf_counter() - self.t / self.speed
            ahead = self.t / self.speed - (time.perf_counter() - self.wall0)
            if ahead > 0:
                time.sleep(ahead)
        info = dict(true_pitch=true_pitch, v=v, v_want=v_want, t=self.t)
        return self._obs(), float(reward), bool(fell), bool(truncated), info

    def close(self):
        if self.viewer is not None:
            self.viewer.close()
            self.viewer = None
