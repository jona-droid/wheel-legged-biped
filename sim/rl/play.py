"""
Watch a policy in the MuJoCo window.

    python play.py runs/ppo/best.zip                     # drive test, real time
    python play.py runs/ppo/best.zip --test push --speed 0.3
    python play.py --pid --test drive                    # the firmware PID for comparison
    python play.py runs/ppo/best.zip --random            # a random training-style episode
"""
import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from evaluate import SCENARIOS, run  # noqa: E402
from pid_policy import PIDPolicy  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("model", nargs="?", default="")
ap.add_argument("--pid", action="store_true", help="use the firmware PID instead of a policy")
ap.add_argument("--test", default="drive", choices=[k.split()[0] for k in SCENARIOS] + list(SCENARIOS),
                help="scenario: " + ", ".join(SCENARIOS))
ap.add_argument("--speed", type=float, default=1.0, help="1 = real time, 0.3 = slow motion")
ap.add_argument("--random", action="store_true", help="random episode like in training")
ap.add_argument("--seed", type=int, default=0)
a = ap.parse_args()

if a.pid or not a.model:
    pf = lambda env: PIDPolicy(env)  # noqa: E731
else:
    from stable_baselines3 import PPO
    model = PPO.load(a.model, device="cpu")
    pf = lambda env: model  # noqa: E731

if a.random:
    from biped_env import BipedBalanceEnv
    import time
    env = BipedBalanceEnv(render_mode="human", seed=a.seed, speed=a.speed, policy_hz=200 if (a.pid or not a.model) else 100)
    obs, _ = env.reset()
    pol = pf(env)
    if hasattr(pol, "reset"):
        pol.reset()
    while True:
        act, _ = pol.predict(obs, deterministic=True)
        obs, r, term, trunc, info = env.step(act)
        if term or trunc:
            break
    print("FELL" if term else "stayed up")
    while env.viewer.is_running():
        env.viewer.sync(); time.sleep(0.03)
else:
    scen = next(v for k, v in SCENARIOS.items() if k == a.test or k.split()[0] == a.test)
    fell, _ = run(pf, scen, seed=a.seed, render=True, speed=a.speed, policy_hz=200 if (a.pid or not a.model) else 100)
    print("FELL" if fell else "stayed up")
