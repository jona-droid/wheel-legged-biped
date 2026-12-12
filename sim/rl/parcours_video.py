"""
Videos of the parcours (called by `python parcours.py <model> --video`, or directly):

    python parcours_video.py runs/parcours/best.zip [--only main|race|lean]

  main  PPO drives the course: chase camera + overview map with the driven path
  race  PPO vs the firmware PID on the same course (harder robot: weak motors, delay, pushes)
  lean  slow motion of the slalom, legs leaning into the turns vs not leaning
On Linux without a screen set MUJOCO_GL=egl.
"""
import argparse
import math
import os
import sys

import mujoco
import numpy as np
from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import parcours as P  # noqa: E402
from make_videos import font, gif, title_card, write  # noqa: E402
from pid_policy import PIDPolicy  # noqa: E402

FPS = 30
GREEN, ORANGE, BLUE = (120, 220, 140), (255, 150, 90), (150, 210, 255)


class CourseRun:
    """Drives the course step by step; renders a chase view and an overview map."""

    def __init__(self, policy_fn, scen=None, label="PPO policy", color=GREEN, policy_hz=100,
                 trail_rgba=(0.3, 1.0, 0.45, 1.0), chase_az=25.0):
        self.env = P.make_env(scen, policy_hz=policy_hz)
        self.obs, _ = self.env.reset(seed=0)
        self.env.m.mat_reflectance[:] = 0.02      # less mirror-like floor for video
        self.drv = P.CourseDriver()
        self.pol = policy_fn(self.env)
        if hasattr(self.pol, "reset"):
            self.pol.reset()
        self.label, self.color, self.trail_rgba = label, color, np.array(trail_rgba, dtype=np.float32)
        self.done = self.fell = False
        self.finish_t = self.fell_t = None
        self.trail = []
        self.heading = 90.0
        self.chase_az = chase_az
        self.renderers = {}
        self.opt = mujoco.MjvOption()

    # ------------------------------------------------------------ simulation
    def advance_to(self, t):
        e = self.env
        while not self.done and e.t < t:
            self.drv(e)
            a, _ = self.pol.predict(self.obs, deterministic=True)
            self.obs, r, term, trunc, info = e.step(a)
            if not self.trail or np.linalg.norm(e.d.qpos[:2] - self.trail[-1]) > 0.02:
                self.trail.append(e.d.qpos[:2].copy())
            if term:
                self.fell, self.fell_t, self.done = True, e.t, True
            if self.drv.done and self.finish_t is None:
                self.finish_t = e.t
            if trunc or (self.finish_t is not None and e.t > self.finish_t + 3):
                self.done = True
        if self.fell:            # let it tip over with the motors off
            while e.t < t and e.t < self.fell_t + 1.5:
                for side in ("R", "L"):
                    e.d.actuator(f"{side}_wheel").ctrl[0] = 0
                mujoco.mj_step(e.m, e.d)
                e.t += e.m.opt.timestep
        elif self.finish_t is not None:
            e.t = max(e.t, t)    # clock keeps running while it stands at the finish

    # ------------------------------------------------------------ rendering
    def _renderer(self, w, h):
        if (w, h) not in self.renderers:
            self.renderers[(w, h)] = mujoco.Renderer(self.env.m, h, w, max_geom=20000)
        return self.renderers[(w, h)]

    def _add_trail(self, scn, radius=0.012):
        for p in self.trail[::2]:
            if scn.ngeom >= scn.maxgeom:
                break
            mujoco.mjv_initGeom(scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE, np.array([radius, 0, 0]),
                                np.array([p[0], p[1], 0.004]), np.eye(3).flatten(), self.trail_rgba)
            scn.ngeom += 1

    def chase(self, w, h, distance=0.85, elevation=-14):
        e = self.env
        R = e.d.xmat[e.body].reshape(3, 3)
        hd = math.degrees(math.atan2(R[1, 1], R[0, 1]))
        diff = (hd - self.heading + 180) % 360 - 180
        self.heading += 0.08 * diff               # smooth camera turn
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = [e.d.qpos[0], e.d.qpos[1], 0.11]
        cam.distance, cam.azimuth, cam.elevation = distance, self.heading + self.chase_az, elevation
        r = self._renderer(w, h)
        r.update_scene(e.d, cam, self.opt)
        self._add_trail(r.scene, 0.006)
        return Image.fromarray(r.render())

    def overview(self, w, h, distance=3.4, elevation=-72):
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = [0.35, 1.75, 0.0]
        cam.distance, cam.azimuth, cam.elevation = distance, 0, elevation
        r = self._renderer(w, h)
        r.update_scene(self.env.d, cam, self.opt)
        self._add_trail(r.scene)
        return Image.fromarray(r.render())

    # ------------------------------------------------------------ HUD
    def gauges(self, img, x0, y0, small=False):
        e, d = self.env, ImageDraw.Draw(img)
        f = font(16 if small else 20)
        v = math.hypot(e.d.qvel[0], e.d.qvel[1])
        rows = [("speed", f"{v:4.2f} m/s"), ("height", f"{e.h * 1000:3.0f} mm"),
                ("lean", f"{e._true_roll():+5.1f} deg"), ("legs", f"{e.dh * 2000:+4.0f} mm")]
        lh = 22 if small else 28
        d.rectangle([x0 - 8, y0 - 6, x0 + (190 if small else 235), y0 + lh * len(rows) + 2], fill=(0, 0, 0))
        for k, (n, val) in enumerate(rows):
            d.text((x0, y0 + k * lh), n, font=f, fill=(170, 180, 195))
            d.text((x0 + (75 if small else 90), y0 + k * lh), val, font=f, fill=(255, 255, 255))

    def status(self):
        if self.fell:
            return "FELL", (255, 70, 70)
        if self.finish_t is not None:
            return f"FINISH  {self.finish_t:.1f} s", (255, 215, 60)
        return None, None


def banner(img, title, color, section, t):
    d = ImageDraw.Draw(img)
    d.rectangle([0, 0, img.width, 50], fill=(0, 0, 0))
    d.text((14, 9), title, font=font(28), fill=color)
    d.text((img.width - 120, 14), f"t = {t:4.1f} s", font=font(20), fill=(220, 220, 220))
    if section:
        w = d.textlength(section, font=font(26))
        d.rectangle([img.width / 2 - w / 2 - 12, 60, img.width / 2 + w / 2 + 12, 98], fill=(15, 20, 30))
        d.text((img.width / 2 - w / 2, 64), section, font=font(26), fill=BLUE)


def big_text(img, text, color, y=None):
    d = ImageDraw.Draw(img)
    f = font(56)
    w = d.textlength(text, font=f)
    y = img.height // 2 - 40 if y is None else y
    d.rectangle([img.width / 2 - w / 2 - 20, y - 8, img.width / 2 + w / 2 + 20, y + 70], fill=(0, 0, 0))
    d.text((img.width / 2 - w / 2, y), text, font=f, fill=color)


# ---------------------------------------------------------------- clips
def clip_main(model, out):
    W, H = 1280, 720
    run = CourseRun(lambda e: model)
    frames = title_card("Parcours", "PPO balances, a path follower steers: slalom, U-turn with leaning, limbo bar (crouch)", W, H)
    k = 0
    while not (run.done and (run.finish_t is None or run.env.t > run.finish_t + 2)) and k < 60 * FPS:
        k += 1
        run.advance_to(k / FPS)
        img = run.chase(W, H)
        inset = run.overview(400, 300)
        img.paste(inset, (W - 410, 60))
        ImageDraw.Draw(img).rectangle([W - 411, 59, W - 9, 361], outline=(255, 255, 255), width=2)
        banner(img, "PPO policy drives the parcours", GREEN, run.drv.section(run.env), run.env.t)
        run.gauges(img, 22, H - 135)
        s, c = run.status()
        if s:
            big_text(img, s, c)
        frames.append(np.array(img))
    write(os.path.join(out, "parcours_ppo.mp4"), frames)
    gif(os.path.join(out, "parcours_ppo.gif"), frames[FPS * 2::2], fps=10, scale=0.35)
    print("PPO finish", run.finish_t, "fell", run.fell)


RACE = dict(motor=0.6, latency=2, com=0.005, pushes=[(6.0, 1.2), (13.0, -1.2), (21.0, 1.2)])


def clip_race(model, out, scen=RACE):
    W, H = 640, 544
    runs = [CourseRun(lambda e: PIDPolicy(e), scen, "Hand-tuned PID", ORANGE, policy_hz=200, trail_rgba=(1, .55, .2, 1)),
            CourseRun(lambda e: model, scen, "PPO policy", GREEN)]
    frames = title_card("PID vs PPO on the parcours",
                        "Harder robot: motors 40% weaker, battery 5 mm off-centre, 3 pushes on the way", 2 * W, H)
    k = 0
    while not all(r.done and (r.finish_t is None or r.env.t > r.finish_t + 2) or (r.fell and r.env.t > r.fell_t + 1.5)
                  for r in runs) and k < 60 * FPS:
        k += 1
        panels = []
        for r in runs:
            r.advance_to(k / FPS)
            img = r.chase(W, 360, distance=0.9)
            ov = r.overview(W, 184, distance=2.3, elevation=-80)
            full = Image.new("RGB", (W, H))
            full.paste(img, (0, 0))
            full.paste(ov, (0, 360))
            d = ImageDraw.Draw(full)
            d.rectangle([0, 0, W, 40], fill=(0, 0, 0))
            d.text((10, 6), r.label, font=font(24), fill=r.color)
            d.text((W - 110, 10), f"t = {k / FPS:4.1f} s", font=font(18), fill=(220, 220, 220))
            if any(pt <= r.env.t < pt + 0.4 for pt, f in r.env.pushes) and not r.fell:
                d.text((W // 2 - 45, 50), "PUSH!", font=font(30), fill=(255, 200, 40))
            r.gauges(full, 14, 360 - 100, small=True)
            s, c = r.status()
            if s:
                big_text(full, s, c, y=50)
            panels.append(np.array(full))
        frames.append(np.hstack(panels))
    write(os.path.join(out, "parcours_pid_vs_ppo.mp4"), frames)
    for r in runs:
        print(r.label, "finish", r.finish_t, "fell", r.fell)


def clip_lean(model, out):
    """Slow motion through the slalom from behind: lean on vs lean off."""
    W, H = 640, 480
    runs = [CourseRun(lambda e: model, dict(lean=0.0), "No leaning", ORANGE, chase_az=0.0),
            CourseRun(lambda e: model, dict(lean=3.0), "Leaning into turns", GREEN, chase_az=0.0)]
    frames = title_card("Leaning into the turns", "Outer leg longer, like a cyclist. Slow motion x0.5, view from behind", 2 * W, H)
    t0, t1, slow = 2.0, 10.0, 0.5
    for r in runs:
        r.advance_to(t0)
    k = 0
    while t0 + k / FPS * slow < t1:
        k += 1
        t = t0 + k / FPS * slow
        panels = []
        for r in runs:
            r.advance_to(t)
            img = r.chase(W, H, distance=0.6, elevation=-6)
            d = ImageDraw.Draw(img)
            d.rectangle([0, 0, W, 40], fill=(0, 0, 0))
            d.text((10, 6), r.label, font=font(24), fill=r.color)
            d.text((W - 150, 10), "slow motion", font=font(18), fill=(220, 220, 220))
            r.gauges(img, 14, H - 110, small=True)
            panels.append(np.array(img))
        frames.append(np.hstack(panels))
    write(os.path.join(out, "parcours_leaning.mp4"), frames)
    gif(os.path.join(out, "parcours_leaning.gif"), frames[FPS * 2::2], fps=10, scale=0.4)


def main(model_path=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("model", nargs="?", default=model_path)
    ap.add_argument("--only", default="", help="main, race or lean")
    ap.add_argument("--out", default=os.path.join(HERE, "videos"))
    a = ap.parse_args([] if model_path else None)
    if model_path:
        a.model = model_path
    from stable_baselines3 import PPO
    model = PPO.load(a.model, device="cpu")
    for c in ([a.only] if a.only else ["main", "race", "lean"]):
        globals()[f"clip_{c}"](model, a.out)


if __name__ == "__main__":
    main()
