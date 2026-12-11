"""
Compare a trained PPO policy with the firmware PID on the same fixed test scenarios.

    python evaluate.py runs/ppo/best.zip
    python evaluate.py --pid-only          # just the PID baseline
Prints a table (stayed up, mean |tilt|, speed error) and saves eval_compare.png.
"""
import argparse
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from biped_env import BipedBalanceEnv  # noqa: E402
from pid_policy import PIDPolicy  # noqa: E402


def drive(t):
    return 0.35 if 2 < t < 5 else (-0.35 if 7 < t < 9 else 0.0)


SCENARIOS = {
    "push":            dict(pushes=[(3.0, 1.2), (6.5, -1.2)], cmd=lambda t: 0.0),
    "big push":        dict(pushes=[(3.0, 1.8)], cmd=lambda t: 0.0),
    "drive":           dict(pushes=[], cmd=drive),
    "weak motors":     dict(motor=0.6, pushes=[(3.0, 1.0)], cmd=drive),
    "crouched 75 mm":  dict(depth=0.075, pushes=[(3.0, 1.2)], cmd=drive),
    "tall 140 mm":     dict(depth=0.140, pushes=[(3.0, 1.2)], cmd=drive),
    "battery +6 mm":   dict(com=0.006, pushes=[], cmd=drive),
    "slow loop (3)":   dict(latency=3, pushes=[(3.0, 1.0)], cmd=drive),
}
BASE = dict(depth=0.110, motor=1.0, com=0.0, latency=2, tilt=3.0)


def run(policy_fn, scen, seed=0, render=False, speed=1.0, policy_hz=100):
    env = BipedBalanceEnv(render_mode="human" if render else None, randomize=False,
                          fixed=dict(BASE, **scen), seed=seed, speed=speed, policy_hz=policy_hz)
    obs, _ = env.reset(seed=seed)
    pol = policy_fn(env)
    if hasattr(pol, "reset"):
        pol.reset()
    log = dict(t=[], pitch=[], v=[], v_want=[], a=[])
    fell = False
    while True:
        a, _ = pol.predict(obs, deterministic=True)
        obs, r, term, trunc, info = env.step(a)
        for k, val in (("t", info["t"]), ("pitch", info["true_pitch"]), ("v", info["v"]), ("v_want", info["v_want"]), ("a", float(a[0]))):
            log[k].append(val)
        if term:
            fell = True
        if term or trunc:
            break
    if render and env.viewer is not None:
        import time
        print("done - close the window to continue")
        while env.viewer.is_running():
            env.viewer.sync(); time.sleep(0.03)
    env.close()
    return fell, {k: np.array(v) for k, v in log.items()}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("model", nargs="?", default="", help="PPO .zip to evaluate")
    ap.add_argument("--pid-only", action="store_true")
    a = ap.parse_args()
    policies = {"PID": lambda env: PIDPolicy(env)}
    if a.model and not a.pid_only:
        from stable_baselines3 import PPO
        model = PPO.load(a.model, device="cpu")
        policies["PPO"] = lambda env: model
    results = {}
    print(f"{'scenario':16s}" + "".join(f"| {n:^28s}" for n in policies))
    print(f"{'':16s}" + "| up  |tilt| deg  speed err m/s " * len(policies))
    for name, scen in SCENARIOS.items():
        row = f"{name:16s}"
        for pn, pf in policies.items():
            fell, log = run(pf, scen, policy_hz=200 if pn == "PID" else 100)   # PID at its firmware rate
            results[(name, pn)] = (fell, log)
            row += f"| {'no ' if fell else 'yes'}   {np.mean(np.abs(log['pitch'])):5.2f}       {np.sqrt(np.mean((log['v'] - log['v_want'])**2)):5.3f}     "
        print(row)
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(len(SCENARIOS), 2, figsize=(12, 2.2 * len(SCENARIOS)), sharex=True)
    for i, name in enumerate(SCENARIOS):
        for pn in policies:
            fell, log = results[(name, pn)]
            axs[i, 0].plot(log["t"], log["pitch"], label=pn + (" (fell)" if fell else ""))
            axs[i, 1].plot(log["t"], log["v"], label=pn)
        axs[i, 1].plot(log["t"], log["v_want"], "k--", lw=1, label="command")
        axs[i, 0].set_ylabel(name, fontsize=8); axs[i, 0].legend(fontsize=7); axs[i, 1].legend(fontsize=7)
    axs[0, 0].set_title("tilt (deg)"); axs[0, 1].set_title("forward speed (m/s)")
    axs[-1, 0].set_xlabel("time (s)"); axs[-1, 1].set_xlabel("time (s)")
    fig.tight_layout(); fig.savefig(os.path.join(os.getcwd(), "eval_compare.png"), dpi=110)
    print("saved eval_compare.png")


if __name__ == "__main__":
    main()
