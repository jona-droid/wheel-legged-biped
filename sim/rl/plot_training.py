"""Plot a training run's progress.csv:  python plot_training.py runs/ppo  -> runs/ppo/training_curve.png"""
import csv
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

run = sys.argv[1] if len(sys.argv) > 1 else "runs/ppo"
out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(run, "training_curve.png")
rows = list(csv.DictReader(open(os.path.join(run, "progress.csv"))))
tr = [(float(r["time/total_timesteps"]), float(r["rollout/ep_len_mean"]) / 100, float(r["rollout/ep_rew_mean"]))
      for r in rows if r.get("rollout/ep_len_mean")]
fig, ax = plt.subplots(1, 2, figsize=(11, 3.8))
ax[0].plot([t / 1e6 for t, _, _ in tr], [l for _, l, _ in tr], color="#2f6fd0", lw=2)
ax[0].axhline(10, color="#999", ls="--", lw=1); ax[0].text(0.02, 10.2, "full episode (10 s)", fontsize=9, color="#666")
ax[0].set(xlabel="training steps (millions)", ylabel="seconds before falling", title="How long it stays up", ylim=(0, 11))
ax[1].plot([t / 1e6 for t, _, _ in tr], [r for _, _, r in tr], color="#2f9e44", lw=2)
ax[1].set(xlabel="training steps (millions)", ylabel="reward per episode", title="Reward (upright + follows speed command)")
for a in ax:
    a.grid(alpha=0.3)
fig.tight_layout(); fig.savefig(out, dpi=120)
print("saved", out)
