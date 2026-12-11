"""
Render demo videos of the trained policy (no window needed; uses MuJoCo's offscreen renderer).

    python make_videos.py pretrained/ppo_balance_1.5M.zip            # all clips -> videos/
    python make_videos.py pretrained/ppo_balance_1.5M.zip --only duel
Clips:
  duel      PPO and the firmware PID side by side, same test (weak motors + drive + push)
  push      PPO recovering from pushes, slow-motion replay of each push
  heights   PPO at 4 leg heights / motor strengths at once (domain randomisation)
  learning  the same test at different training stages (needs --ckpts runs/<name>)
On Linux without a screen set MUJOCO_GL=egl.
"""
import argparse
import glob
import os
import re
import sys

import imageio.v2 as imageio
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from biped_env import BipedBalanceEnv  # noqa: E402
from evaluate import BASE, SCENARIOS  # noqa: E402
from pid_policy import PIDPolicy  # noqa: E402

W, H = 640, 480
FPS = 30


def font(size):
    for f in ("DejaVuSans-Bold.ttf", "arialbd.ttf", "Arial Bold.ttf"):
        try:
            return ImageFont.truetype(f, size)
        except OSError:
            pass
    return ImageFont.load_default()


F_BIG, F_SMALL = font(30), font(18)


class Episode:
    """One simulated episode that can be stepped frame by frame and rendered."""

    def __init__(self, policy_fn, scen, label, color, policy_hz=100, seed=0, w=W, h=H, azimuth=135, distance=0.75):
        self.env = BipedBalanceEnv(randomize=False, fixed=dict(BASE, **scen), seed=seed, policy_hz=policy_hz)
        self.obs, _ = self.env.reset(seed=seed)
        self.pol = policy_fn(self.env)
        if hasattr(self.pol, "reset"):
            self.pol.reset()
        self.label, self.color = label, color
        self.done = self.fell = False
        e = self.env
        self.r = mujoco.Renderer(e.m, h, w)
        self.cam = mujoco.MjvCamera()
        self.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        self.cam.trackbodyid = e.body
        self.cam.distance, self.cam.azimuth, self.cam.elevation = distance, azimuth, -12
        self.opt = mujoco.MjvOption()
        self.fell_t = None

    def advance_to(self, t):
        e = self.env
        while not self.done and e.t < t:
            a, _ = self.pol.predict(self.obs, deterministic=True)
            self.obs, r, term, trunc, info = e.step(a)
            if term:
                self.fell, self.fell_t = True, e.t
            self.done = term or trunc
        # after a fall keep the physics running with the motors off, so it visibly tips over
        if self.fell:
            while e.t < t and e.t < self.fell_t + 1.5:
                for side in ("R", "L"):
                    e.d.actuator(f"{side}_wheel").ctrl[0] = 0
                mujoco.mj_step(e.m, e.d)
                e.t += e.m.opt.timestep

    def pushing(self):
        return any(pt <= self.env.t < pt + 0.35 for pt, f in self.env.pushes)

    def frame(self, sub=""):
        self.r.update_scene(self.env.d, self.cam, self.opt)
        img = Image.fromarray(self.r.render())
        d = ImageDraw.Draw(img)
        small = img.width < 600
        fb, fs = (font(20), font(14)) if small else (F_BIG, F_SMALL)
        d.rectangle([0, 0, img.width, 32 if small else 44], fill=(0, 0, 0))
        d.text((10, 5 if small else 7), self.label, font=fb, fill=self.color)
        d.text((img.width - (80 if small else 120), 9 if small else 13), f"t = {self.env.t:4.1f} s", font=fs, fill=(220, 220, 220))
        if sub:
            d.text((14, img.height - 30), sub, font=F_SMALL, fill=(235, 235, 235))
        if self.pushing():
            d.text((img.width // 2 - 50, 60), "PUSH!", font=F_BIG, fill=(255, 200, 40))
        v_want = self.env.cmd_now
        if abs(v_want) > 0.01:
            d.text((img.width - 230, img.height - 30), ("driving forward" if v_want > 0 else "driving backward"),
                   font=F_SMALL, fill=(150, 220, 255))
        if self.fell:
            d.text((img.width // 2 - 60, img.height // 2 - 20), "FELL", font=font(48), fill=(255, 70, 70))
        return np.array(img)


def write(path, frames, fps=FPS):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    imageio.mimsave(path, frames, fps=fps, codec="libx264", quality=8, macro_block_size=8)
    print("wrote", path)


def gif(path, frames, fps=10, scale=0.4):
    small = [np.array(Image.fromarray(f).resize((int(f.shape[1] * scale), int(f.shape[0] * scale)))) for f in frames[::3]]
    imageio.mimsave(path, small, duration=1 / fps, loop=0)
    print("wrote", path)


def title_card(text, sub, w, h, n=FPS * 2):
    img = Image.new("RGB", (w, h), (18, 22, 30))
    d = ImageDraw.Draw(img)
    d.text((40, h // 2 - 50), text, font=font(40), fill=(255, 255, 255))
    d.text((40, h // 2 + 10), sub, font=F_SMALL, fill=(180, 190, 205))
    return [np.array(img)] * n


def clip_duel(model, out):
    scen = dict(SCENARIOS["weak motors"])
    eps = [Episode(lambda e: PIDPolicy(e), scen, "Hand-tuned PID", (255, 150, 90), policy_hz=200),
           Episode(lambda e: model, scen, "PPO policy", (120, 220, 140))]
    frames = title_card("PID vs PPO", "Same robot, same test: motors 40% weaker, driving, and a push at t = 3 s", 2 * W, H)
    for k in range(int(10 * FPS)):
        t = (k + 1) / FPS
        for e in eps:
            e.advance_to(t)
        frames.append(np.hstack([eps[0].frame(), eps[1].frame()]))
    write(os.path.join(out, "duel_pid_vs_ppo.mp4"), frames)
    gif(os.path.join(out, "duel_pid_vs_ppo.gif"), frames[FPS * 2:])


def clip_push(model, out):
    scen = dict(pushes=[(2.0, 1.4), (5.0, -1.6), (8.0, 1.8)], cmd=lambda t: 0.0)
    ep = Episode(lambda e: model, scen, "PPO: push recovery", (120, 220, 140), azimuth=180, distance=0.6)
    frames = title_card("Push recovery", "Three pushes from the front and back, slow motion around each push", W, H)
    t = 0.0
    while t < 10.0:
        slow = any(pt - 0.2 <= t < pt + 1.2 for pt, f in ep.env.pushes)
        t += (0.25 if slow else 1.0) / FPS
        ep.advance_to(t)
        frames.append(ep.frame("slow motion x4" if slow else ""))
    write(os.path.join(out, "push_recovery.mp4"), frames)


def clip_heights(model, out):
    cfgs = [(0.075, 0.6, "75 mm, weak motors"), (0.110, 1.0, "110 mm, normal"),
            (0.140, 1.4, "140 mm, strong motors"), (0.090, 0.8, "90 mm, battery off-centre")]
    eps = []
    for i, (dep, mot, txt) in enumerate(cfgs):
        scen = dict(depth=dep, motor=mot, com=0.006 if i == 3 else 0.0, pushes=[(3.0 + i * 0.5, 1.2)],
                    cmd=SCENARIOS["drive"]["cmd"])
        eps.append(Episode(lambda e: model, scen, txt, (120, 220, 140), w=W // 2 + 80, h=H // 2 + 60, azimuth=165, distance=0.6))
    frames = title_card("One policy, many robots", "Trained with random heights, motors and weights: the same network handles all of them", 2 * eps[0].r.width, 2 * eps[0].r.height)
    for k in range(int(10 * FPS)):
        t = (k + 1) / FPS
        for e in eps:
            e.advance_to(t)
        f = [e.frame() for e in eps]
        frames.append(np.vstack([np.hstack(f[:2]), np.hstack(f[2:])]))
    write(os.path.join(out, "one_policy_many_robots.mp4"), frames)


def clip_learning(ckpt_dir, out):
    from stable_baselines3 import PPO
    ck = sorted(glob.glob(os.path.join(ckpt_dir, "ckpt_*_steps.zip")), key=lambda p: int(re.findall(r"(\d+)_steps", p)[0]))
    want = [50_000, 100_000, 150_000, 1_500_000]
    pick = []
    for w_ in want:
        best = min(ck, key=lambda p: abs(int(re.findall(r"(\d+)_steps", p)[0]) - w_))
        if best not in pick:
            pick.append(best)
    scen = dict(SCENARIOS["drive"], pushes=[(3.0, 1.0)])
    eps = []
    for p in pick:
        n = int(re.findall(r"(\d+)_steps", p)[0])
        m = PPO.load(p, device="cpu")
        eps.append(Episode(lambda e, m=m: m, scen, f"after {n // 1000}k steps", (255, 220, 120), w=W // 2 + 80, h=H // 2 + 60, azimuth=165, distance=0.6))
    frames = title_card("Watching it learn", "The same test after more and more training (100 steps = 1 simulated second)", 2 * eps[0].r.width, 2 * eps[0].r.height)
    for k in range(int(10 * FPS)):
        t = (k + 1) / FPS
        for e in eps:
            e.advance_to(t)
        f = [e.frame() for e in eps]
        while len(f) < 4:
            f.append(np.zeros_like(f[0]))
        frames.append(np.vstack([np.hstack(f[:2]), np.hstack(f[2:])]))
    write(os.path.join(out, "learning_progress.mp4"), frames)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("model", nargs="?", default=os.path.join(HERE, "pretrained", "ppo_balance_1.5M.zip"))
    ap.add_argument("--ckpts", default="", help="run folder with ckpt_*_steps.zip for the learning clip")
    ap.add_argument("--only", default="", help="duel, push, heights or learning")
    ap.add_argument("--out", default=os.path.join(HERE, "videos"))
    a = ap.parse_args()
    from stable_baselines3 import PPO
    model = PPO.load(a.model, device="cpu")
    todo = [a.only] if a.only else ["duel", "push", "heights"] + (["learning"] if a.ckpts else [])
    for c in todo:
        if c == "learning":
            clip_learning(a.ckpts, a.out)
        else:
            globals()[f"clip_{c}"](model, a.out)


if __name__ == "__main__":
    main()
