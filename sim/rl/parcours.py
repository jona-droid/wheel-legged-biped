"""
Parcours demo: the biped drives a course (slalom, U-turn, limbo bar) on its own.

    python parcours.py runs/parcours/best.zip               # opens the MuJoCo viewer
    python parcours.py runs/parcours/best.zip --pid         # same course with the firmware PID
    python parcours.py runs/parcours/best.zip --video       # renders videos/parcours_*.mp4 (MUJOCO_GL=egl on Linux)

Who does what (same split as on the real robot):
    course driver (this file)  pure pursuit on the planned path -> speed, turn and height commands
                               (the "joystick")
    firmware layer (env)       ramps the commands, turns by driving the wheels at u -+ turn,
                               ramps the leg height and leans into turns (outer leg longer)
    PPO policy                 balancing: one wheel command 100 times per second
"""
import argparse
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from biped_env import BipedBalanceEnv  # noqa: E402

# ---------------------------------------------------------------- the course
# The robot starts at (0, 0) looking along +y.
SLALOM_Y0, SLALOM_LEN, SLALOM_A = 0.6, 2.4, 0.28      # 2 full waves around 4 cones
UTURN_C, UTURN_R = (0.40, 3.25), 0.40                 # right-hand U-turn
BACK_X = 0.80
BAR_Y, BAR_Z = 1.45, 0.212                            # limbo bar: bottom edge 212 mm above the floor
CROUCH = (2.35, 0.85)                                 # crouch between these y values on the way back
FINISH_Y = -0.10
H_STAND, H_CROUCH = 0.110, 0.075
CONES = [(0.0, SLALOM_Y0 + 0.3 + 0.6 * k) for k in range(4)]


def build_path(ds=0.01):
    pts = [(0.0, y) for y in np.arange(0.0, SLALOM_Y0, ds)]
    for y in np.arange(SLALOM_Y0, SLALOM_Y0 + SLALOM_LEN, ds / 2):
        pts.append((SLALOM_A * math.sin(2 * math.pi * (y - SLALOM_Y0) / 1.2), y))
    for y in np.arange(SLALOM_Y0 + SLALOM_LEN, UTURN_C[1], ds):
        pts.append((0.0, y))
    for a in np.arange(math.pi, 0.0, -ds / UTURN_R):
        pts.append((UTURN_C[0] + UTURN_R * math.cos(a), UTURN_C[1] + UTURN_R * math.sin(a)))
    # ease from the end of the U-turn (x = 1.10) onto the return straight
    for y in np.arange(UTURN_C[1], FINISH_Y - 0.6, -ds):
        pts.append((BACK_X, y))
    p = np.array(pts)
    seg = np.linalg.norm(np.diff(p, axis=0), axis=1)
    keep = np.concatenate([[True], seg > 1e-4])
    p = p[keep]
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])
    return p, s


PATH, ARC = build_path()


def course_xml():
    g = []
    # planned path: light dashes on the floor
    for i in range(0, len(PATH) - 6, 8):
        (x0, y0), (x1, y1) = PATH[i], PATH[i + 4]
        L = math.hypot(x1 - x0, y1 - y0)
        ang = math.degrees(math.atan2(y1 - y0, x1 - x0))
        g.append(f'<geom type="box" pos="{(x0 + x1) / 2:.3f} {(y0 + y1) / 2:.3f} 0.0006" size="{L / 2:.3f} 0.006 0.0005" '
                 f'euler="0 0 {ang:.1f}" rgba=".55 .8 1 .55"/>')
    # cones: orange with a white band
    for (x, y) in CONES:
        g.append(f'<geom type="cylinder" pos="{x} {y} 0.003" size="0.06 0.003" rgba=".15 .15 .15 1"/>')
        for k, (r, c) in enumerate([(0.040, "1 .45 .05"), (0.033, "1 1 1"), (0.026, "1 .45 .05"), (0.016, "1 .45 .05")]):
            g.append(f'<geom type="cylinder" pos="{x} {y} {0.02 + 0.04 * k:.3f}" size="{r} 0.02" rgba="{c} 1"/>')
    # limbo bar across the return straight
    for dx in (-0.22, 0.22):
        g.append(f'<geom type="cylinder" pos="{BACK_X + dx} {BAR_Y} {(BAR_Z + 0.04) / 2:.3f}" size="0.012 {(BAR_Z + 0.04) / 2:.3f}" rgba=".9 .9 .9 1"/>')
        g.append(f'<geom type="cylinder" pos="{BACK_X + dx} {BAR_Y} 0.004" size="0.05 0.004" rgba=".2 .2 .2 1"/>')
    for k in range(6):          # red/white striped bar
        x = BACK_X - 0.22 + 0.44 * (k + 0.5) / 6
        c = "1 .15 .15" if k % 2 == 0 else "1 1 1"
        g.append(f'<geom type="box" pos="{x:.3f} {BAR_Y} {BAR_Z + 0.008:.3f}" size="{0.44 / 12:.3f} 0.008 0.008" rgba="{c} 1"/>')
    # start and finish lines
    for (x, y, c) in ((0.0, 0.0, "1 1 1"), (BACK_X, FINISH_Y, "1 .85 .1")):
        g.append(f'<geom type="box" pos="{x} {y} 0.0008" size="0.2 0.012 0.0006" rgba="{c} 1"/>')
    return "\n    ".join(g)


# ---------------------------------------------------------------- the driver
class CourseDriver:
    """Pure pursuit: steer towards the path point LOOK m ahead, slow down for curves, crouch at the bar."""
    LOOK = 0.22
    V_MAX = 0.33            # speed command (1.0 = full motor speed), 0.33 ~ 0.34 m/s
    TURN_PER_RADS = 1 / 9.7  # turn command per rad/s of yaw rate (measured in the sim)

    def __init__(self):
        self.i = 0
        self.done = False

    def section(self, env):
        x, y = env.d.qpos[0], env.d.qpos[1]
        if self.done:
            return "Finish!"
        if x < 0.45 and y < SLALOM_Y0:
            return "Start"
        if x < 0.45 and y < SLALOM_Y0 + SLALOM_LEN + 0.05:
            return "Slalom"
        if x < BACK_X - 0.05 or y > UTURN_C[1]:
            return "U-turn: leaning into the curve"
        if CROUCH[1] - 0.2 < y < CROUCH[0]:
            return "Limbo bar: crouch to 75 mm"
        return "Back straight" if y > CROUCH[0] else "Sprint to the finish"

    def __call__(self, env):
        d = env.d
        p = d.qpos[0:2].copy()
        R = d.xmat[env.body].reshape(3, 3)
        fwd = np.array([R[0, 1], R[1, 1]])
        fwd /= np.linalg.norm(fwd) + 1e-9
        # nearest path point, searching forward only
        lo, hi = self.i, min(self.i + 80, len(PATH))
        self.i = lo + int(np.argmin(np.linalg.norm(PATH[lo:hi] - p, axis=1)))
        j = min(int(np.searchsorted(ARC, ARC[self.i] + self.LOOK)), len(PATH) - 1)
        to = PATH[j] - p
        alpha = math.atan2(fwd[0] * to[1] - fwd[1] * to[0], fwd @ to)   # + = target is to the left
        curv = 2 * math.sin(alpha) / max(np.linalg.norm(to), 0.05)       # pure pursuit curvature
        v = max(env.cmd_now * 1.04, 0.05)                                 # m/s, from the speed command
        turn = float(np.clip(-v * curv * self.TURN_PER_RADS, -0.12, 0.12))  # + turn = right
        speed = self.V_MAX * (1.0 - 0.3 * min(abs(alpha) / 0.6, 1.0))
        y = p[1]
        crouch = p[0] > BACK_X - 0.3 and CROUCH[1] < y < CROUCH[0]
        if p[0] > BACK_X - 0.3 and y < FINISH_Y:
            self.done = True
        if self.done:
            speed, turn = 0.0, 0.0
        env.ext_cmd = (speed, turn, H_CROUCH if crouch else H_STAND)


def robot_top(env):
    """Highest point of the robot (m), from the geoms' bounding boxes."""
    m, d = env.m, env.d
    zmax = 0.0
    for g in range(m.ngeom):
        if m.geom_bodyid[g] == 0:
            continue
        c, hs = m.geom_aabb[g][:3], m.geom_aabb[g][3:]
        Rg = d.geom_xmat[g].reshape(3, 3)
        zmax = max(zmax, d.geom_xpos[g][2] + (Rg[2] @ c) + np.abs(Rg[2]) @ hs)
    return zmax


def make_env(scen=None, **kw):
    fixed = dict(depth=H_STAND, motor=1.0, com=0.0, latency=2, tilt=1.0, pushes=[], lean=3.0,
                 cmd=lambda t: 0.0, turn=lambda t: 0.0)
    fixed.update(scen or {})
    return BipedBalanceEnv(randomize=False, fixed=fixed, dynamic=True, ep_seconds=60.0,
                           extra_xml=course_xml(), **kw)


def run(policy_fn, scen=None, render_mode=None, speed=1.0, on_step=None, policy_hz=100):
    env = make_env(scen, render_mode=render_mode, speed=speed, policy_hz=policy_hz)
    obs, _ = env.reset(seed=0)
    drv = CourseDriver()
    pol = policy_fn(env)
    log = dict(t=[], x=[], y=[], roll=[], pitch=[], h=[], bar_clear=None, fell=False, finish=None)
    done_t = None
    while True:
        drv(env)
        a, _ = pol.predict(obs, deterministic=True)
        obs, r, term, trunc, info = env.step(a)
        for k, v in (("t", env.t), ("x", env.d.qpos[0]), ("y", env.d.qpos[1]), ("roll", info["true_roll"]),
                     ("pitch", info["true_pitch"]), ("h", env.h)):
            log[k].append(v)
        if abs(env.d.qpos[1] - BAR_Y) < 0.03 and env.d.qpos[0] > BACK_X - 0.3:
            clr = BAR_Z - robot_top(env)
            log["bar_clear"] = clr if log["bar_clear"] is None else min(clr, log["bar_clear"])
        if on_step:
            on_step(env, drv)
        if term:
            log["fell"] = True
            break
        if drv.done and done_t is None:
            done_t = env.t
            log["finish"] = env.t
        if trunc or (done_t is not None and env.t > done_t + 2.0):
            break
    env.close()
    return env, log


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("model", help="trained policy .zip (a --dynamic run, e.g. runs/parcours/best.zip)")
    ap.add_argument("--pid", action="store_true", help="drive the course with the firmware PID instead")
    ap.add_argument("--motor", type=float, default=1.0, help="motor strength (0.6 = 40%% weaker)")
    ap.add_argument("--lean", type=float, default=3.0, help="how much the legs lean into turns (0 = not at all)")
    ap.add_argument("--speed", type=float, default=1.0, help="viewer speed, 0.5 = slow motion")
    ap.add_argument("--video", action="store_true", help="render videos/parcours_*.mp4 instead of opening the viewer")
    a = ap.parse_args()
    if a.video:
        import parcours_video
        parcours_video.main(a.model)
        return
    from stable_baselines3 import PPO
    from pid_policy import PIDPolicy
    model = PPO.load(a.model, device="cpu")
    fn = (lambda e: PIDPolicy(e)) if a.pid else (lambda e: model)
    env, log = run(fn, dict(motor=a.motor, lean=a.lean), render_mode="human", speed=a.speed)
    print("fell" if log["fell"] else f"finished in {log['finish']:.1f} s", "| bar clearance",
          "n/a" if log["bar_clear"] is None else f"{log['bar_clear'] * 1000:.0f} mm",
          f"| max lean {max(np.abs(log['roll'])):.1f} deg")


if __name__ == "__main__":
    main()
