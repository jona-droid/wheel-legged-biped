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

dynamic=True (the "parcours" policy) adds what the firmware does in stage 6 while the policy balances:
random TURN commands (wheels get u -+ turn, like the firmware), random HEIGHT changes (legs ramp
between 75 and 140 mm while driving) and LEANING into turns (outer leg longer, like a cyclist).
The policy then also sees the turn command, the roll angle, the lean and the current height (17 numbers).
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
H_MIN, H_MAX = 0.075, 0.140


_POSE = {}


def servo_pose(depth):
    """Cached servo angles (front, rear) for a wheel depth, rounded to 0.5 mm."""
    k = round(float(np.clip(depth, 0.070, 0.145)) * 2000)
    if k not in _POSE:
        qf, _, qr, _ = B.leg_pose(k / 2000)
        _POSE[k] = (qf, qr)
    return _POSE[k]


class BipedBalanceEnv(gym.Env):
    metadata = {"render_modes": ["human"], "render_fps": 50}

    def __init__(self, render_mode=None, randomize=True, fixed=None, seed=None, speed=1.0, policy_hz=POLICY_HZ,
                 dynamic=False, ep_seconds=EP_SECONDS, extra_xml=""):
        """fixed: dict to pin parts of the randomisation for evaluation, e.g.
        dict(depth=0.110, motor=1.0, com=0.0, latency=2, pushes=[(3.0, 1.2)], cmd=lambda t: 0.0).
        dynamic: also random turns, height changes and leaning into turns (see top of file).
        extra_xml: extra (visual) geoms for the world, e.g. a parcours.
        env.ext_cmd = (speed, turn, height) overrides the random commands (used by the course driver)."""
        super().__init__()
        self.render_mode = render_mode
        self.randomize = randomize
        self.fixed = fixed or {}
        self.speed = speed
        self.policy_hz = policy_hz
        self.dynamic = dynamic
        self.ep_seconds = ep_seconds
        self.extra_xml = extra_xml
        self.ext_cmd = None
        self._models = {}
        self.viewer = None
        n_obs = 5 + 3 * HIST + (3 if dynamic else 0)
        self.observation_space = spaces.Box(-10.0, 10.0, shape=(n_obs,), dtype=np.float32)
        self.action_space = spaces.Box(-1.0, 1.0, shape=(1,), dtype=np.float32)
        self._init_seed = seed

    # ------------------------------------------------------------------ helpers
    def _model(self, depth):
        if depth not in self._models:
            x = B.xml(depth)
            if self.extra_xml:
                x = x.replace('<body name="chassis"', self.extra_xml + '\n    <body name="chassis"', 1)
            self._models[depth] = mujoco.MjModel.from_xml_string(x)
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
        self.acc_roll = math.degrees(math.atan2(acc[0], acc[2]))
        self.roll_rate = math.degrees(gyro[1])
        self.yaw_rate = math.degrees(gyro[2])
        return acc_pitch, rate

    def _true_pitch(self):
        R = self.d.xmat[self.body].reshape(3, 3)
        return math.degrees(math.atan2(R[1, 2], R[2, 2]))

    def _true_roll(self):
        R = self.d.xmat[self.body].reshape(3, 3)
        return math.degrees(math.asin(np.clip(-R[2, 0], -1, 1)))

    def _fwd_speed(self):
        R = self.d.xmat[self.body].reshape(3, 3)
        fwd = np.array([R[0, 1], R[1, 1], 0.0])
        fwd /= np.linalg.norm(fwd) + 1e-9
        return float(np.dot(self.d.qvel[0:3], fwd))

    def _obs(self):
        o = [self.pitch / 30.0, self.rate / 200.0, self.speed_est * 3.0, self.cmd_now * 3.0,
             (self.h - 0.110) / 0.035]
        for k in range(HIST):
            p, r, a = self.hist[-1 - k]
            o += [p / 30.0, r / 200.0, a]
        if self.dynamic:
            o += [self.turn_now * 3.0, self.roll / 30.0, self.dh / 0.03]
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
            self.pushes = [(r.uniform(1.0, self.ep_seconds - 1), r.choice([-1, 1]) * r.uniform(0.4, 1.6))
                           for _ in range(r.integers(0, 3))]
        else:
            self.pushes = []
        if "cmd" in self.fixed:
            self.cmd_fn = self.fixed["cmd"]
        else:
            self.cmd_fn = self._schedule(r, 1.5, 4.0, 0.4, lambda: r.uniform(-0.35, 0.35))
        # dynamic mode: random turn / height schedules and how strongly the legs lean into turns
        if self.dynamic and self.randomize:
            self.turn_fn = self._schedule(r, 1.0, 3.0, 0.5, lambda: r.uniform(-0.25, 0.25))
            self.height_fn = self._schedule(r, 1.5, 4.0, 0.3, lambda: r.uniform(H_MIN, H_MAX), zero=self.depth)
            self.lean_gain = self._pick("lean", lambda: r.uniform(0.0, 3.0))
        else:
            self.turn_fn = self.fixed.get("turn", lambda tt: 0.0)
            self.height_fn = self.fixed.get("height", lambda tt, d0=self.depth: d0)
            self.lean_gain = self.fixed.get("lean", 1.0)

        self.t = 0.0
        self.cmd_now = 0.0
        self.turn_now = 0.0
        self.h = self.depth
        self.roll = 0.0
        self.lean = 0.0
        self.dh = 0.0
        self.speed_est = 0.0
        self.queue = [0.0] * (self.latency + 1)
        self.u = 0.0
        acc_pitch, rate = self._sense()
        self.roll = self.acc_roll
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

    def _schedule(self, r, dmin, dmax, p_zero, sample, zero=0.0):
        segs, t = [], 0.0
        while t < self.ep_seconds:
            segs.append((t, zero if r.random() < p_zero else float(sample())))
            t += r.uniform(dmin, dmax)
        return lambda tt, s=segs: [v for (t0, v) in s if t0 <= tt][-1]

    def _legs(self, dt):
        """Firmware stage 6: ramp height, lean into turns (outer leg longer)."""
        want_h = self.ext_cmd[2] if self.ext_cmd is not None else self.height_fn(self.t)
        self.h += float(np.clip(want_h - self.h, -0.05 * dt, 0.05 * dt))
        v = self.speed_est * B.NO_LOAD_SPEED * B.WHEEL_R
        lean = math.atan2(-v * math.radians(self.yaw_rate), 9.81) * self.lean_gain
        self.lean += (lean - self.lean) * (dt / 0.25)
        self.dh = float(np.clip(math.tan(self.lean) * B.X_WHEEL, -0.03, 0.03))
        for side, dep in (("R", self.h - self.dh), ("L", self.h + self.dh)):
            qf, qr = servo_pose(dep)
            self.d.actuator(f"{side}_hipF").ctrl[0] = qf
            self.d.actuator(f"{side}_hipR").ctrl[0] = qr

    def step(self, action):
        a = float(np.clip(action[0], -1, 1))
        dt = 1.0 / B.LOOP_HZ
        for _ in range(self.ticks_per_step):
            # sensors + complementary filter (same as the firmware)
            acc_pitch, rate = self._sense()
            self.pitch = 0.98 * (self.pitch + rate * dt) + 0.02 * acc_pitch
            self.rate = rate
            if self.dynamic:
                self.roll = 0.98 * (self.roll + self.roll_rate * dt) + 0.02 * self.acc_roll
            want = self.ext_cmd[0] if self.ext_cmd is not None else self.cmd_fn(self.t)
            self.cmd_now += float(np.clip(want - self.cmd_now, -0.6 * dt, 0.6 * dt))
            want_t = self.ext_cmd[1] if self.ext_cmd is not None else self.turn_fn(self.t)
            self.turn_now += float(np.clip(want_t - self.turn_now, -1.5 * dt, 1.5 * dt))
            if self.dynamic:
                self._legs(dt)
            self.speed_est += (a - self.speed_est) * (dt / 0.3)
            self.queue.append(a)
            self.u = self.queue.pop(0)
            for _ in range(self.steps_per_tick):
                for side, sgn in (("R", -1), ("L", +1)):
                    cmd_w = B.deadband_comp(float(np.clip(self.u + sgn * self.turn_now, -1, 1)))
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
        true_roll = self._true_roll()
        fell = abs(true_pitch) > 40 or abs(true_roll) > 45 or self.d.qpos[2] < 0.06
        # every term is >= 0 while it stays up, so staying up always pays more than falling
        reward = (0.5                                                   # alive
                  + 0.5 * math.exp(-(true_pitch / 10.0) ** 2)           # upright
                  + 1.0 * math.exp(-((v - v_want) / 0.15) ** 2)         # follow the speed command
                  - 0.1 * min((a - self.last_a) ** 2 * 25, 1.0))        # smooth commands (motor/battery friendly)
        if fell:
            reward -= 10.0
        self.last_a = a
        truncated = self.t >= self.ep_seconds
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
        info = dict(true_pitch=true_pitch, true_roll=true_roll, v=v, v_want=v_want, t=self.t, h=self.h, dh=self.dh)
        return self._obs(), float(reward), bool(fell), bool(truncated), info

    def close(self):
        if self.viewer is not None:
            self.viewer.close()
            self.viewer = None
