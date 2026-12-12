"""Top view of the parcours: planned path, PPO and PID tracks, plus lean and height along the way.

    python plot_parcours.py pretrained/ppo_parcours.zip [out.png]
"""
import os
import sys
import warnings

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import parcours as P  # noqa: E402
from parcours_video import RACE  # noqa: E402
from pid_policy import PIDPolicy  # noqa: E402

warnings.filterwarnings("ignore")


def main():
    from stable_baselines3 import PPO
    model = PPO.load(sys.argv[1], device="cpu")
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(HERE, "parcours.png")
    runs = [("PPO", lambda e: model, {}, 100, "#2a9d4b"),
            ("PID", lambda e: PIDPolicy(e), {}, 200, "#e07b39"),
            ("PPO, hard robot", lambda e: model, RACE, 100, "#1b6b33"),
            ("PID, hard robot", lambda e: PIDPolicy(e), RACE, 200, "#b34a12")]
    logs = []
    for name, fn, sc, hz, c in runs:
        env, log = P.run(fn, sc, policy_hz=hz)
        res = "fell at %.1f s" % log["t"][-1] if log["fell"] else "finished in %.1f s" % log["finish"]
        print(name, res)
        logs.append((name, log, c, res))

    fig = plt.figure(figsize=(12, 6.2))
    ax = fig.add_axes([0.05, 0.08, 0.38, 0.86])
    ax.plot(P.PATH[:, 0], P.PATH[:, 1], "--", color="#7fb8e6", lw=1.5, label="planned path")
    for (x, y) in P.CONES:
        ax.plot(x, y, "^", color="#ff7a1a", ms=11)
    ax.plot([P.BACK_X - 0.22, P.BACK_X + 0.22], [P.BAR_Y, P.BAR_Y], color="#d62828", lw=4, label="limbo bar")
    for name, log, c, res in logs:
        ls = "-" if "hard" not in name else ":"
        ax.plot(log["x"], log["y"], ls, color=c, lw=2, label=f"{name}: {res}")
        if log["fell"]:
            ax.plot(log["x"][-1], log["y"][-1], "x", color=c, ms=14, mew=3)
    ax.set_aspect("equal"); ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
    ax.set_title("Parcours, top view (start at 0,0)")
    ax.legend(loc="lower right", fontsize=8)
    ax.set_xlim(-0.5, 2.9)

    name, log, c, res = logs[0]
    t = np.array(log["t"])
    a1 = fig.add_axes([0.48, 0.56, 0.5, 0.36])
    a1.plot(t, log["roll"], color=c, label="lean (roll) of the body")
    a1.plot(t, log["pitch"], color="#888888", lw=1, label="tilt (pitch)")
    a1.set_ylabel("deg"); a1.legend(fontsize=8, loc="upper right"); a1.grid(alpha=.3)
    a1.set_title("PPO run: leaning in the slalom and U-turn, crouching under the bar")
    a2 = fig.add_axes([0.48, 0.1, 0.5, 0.36], sharex=a1)
    a2.plot(t, np.array(log["h"]) * 1000, color="#2c6fbb")
    a2.set_ylabel("leg height (mm)"); a2.set_xlabel("time (s)"); a2.grid(alpha=.3)
    fig.savefig(out, dpi=110)
    print("saved", out)


if __name__ == "__main__":
    main()
