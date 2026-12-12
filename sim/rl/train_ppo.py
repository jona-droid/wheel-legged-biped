"""
Train a PPO policy that balances and drives the biped (no window, runs anywhere: laptop or cluster).

    python train_ppo.py                         # 3 M steps, one env per CPU core
    python train_ppo.py --steps 5e6 --envs 32   # bigger run (e.g. on Euler)
    python train_ppo.py --resume runs/ppo/latest.zip

Writes to runs/<name>/: checkpoints every ~250k steps, best.zip (best eval score), latest.zip,
progress.csv (open it in Excel or with `python plot_training.py`). Watch the result with play.py.
"""
import argparse
import os
import sys

import numpy as np
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import CheckpointCallback, EvalCallback
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.logger import configure
from stable_baselines3.common.vec_env import DummyVecEnv, SubprocVecEnv

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from biped_env import BipedBalanceEnv  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", type=float, default=3e6, help="total environment steps (100 per simulated second)")
    ap.add_argument("--envs", type=int, default=0, help="parallel simulations (default: one per CPU core)")
    ap.add_argument("--name", default="ppo", help="run name, output goes to runs/<name>/")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--resume", default="", help="continue from a saved .zip")
    ap.add_argument("--dynamic", action="store_true",
                    help="parcours mode: random turns, height changes and leaning into turns while balancing")
    ap.add_argument("--ckpt-every", type=float, default=250_000, help="save a checkpoint every N steps")
    a = ap.parse_args()

    n_envs = a.envs or int(os.environ.get("SLURM_CPUS_PER_TASK", 0)) or os.cpu_count() or 4
    torch.set_num_threads(1)                    # the sims use the cores, not the tiny network
    out = os.path.join(HERE, "runs", a.name)
    os.makedirs(out, exist_ok=True)
    vec = SubprocVecEnv if n_envs > 1 else DummyVecEnv
    env = make_vec_env(BipedBalanceEnv, n_envs=n_envs, seed=a.seed, vec_env_cls=vec,
                       env_kwargs=dict(dynamic=a.dynamic))
    eval_env = make_vec_env(BipedBalanceEnv, n_envs=1, seed=a.seed + 1000,
                            env_kwargs=dict(dynamic=a.dynamic))

    if a.resume:
        model = PPO.load(a.resume, env=env, device="cpu")
    else:
        model = PPO(
            "MlpPolicy", env, device="cpu", seed=a.seed, verbose=1,
            n_steps=max(256, 4096 // n_envs), batch_size=1024, n_epochs=10,
            learning_rate=3e-4, gamma=0.99, gae_lambda=0.95, clip_range=0.2, ent_coef=0.0,
            policy_kwargs=dict(net_arch=[64, 64], activation_fn=torch.nn.Tanh, log_std_init=-1.0),
        )
    model.set_logger(configure(out, ["stdout", "csv"]))
    every = max(1, int(a.ckpt_every) // n_envs)
    cbs = [CheckpointCallback(every, out, name_prefix="ckpt"),
           EvalCallback(eval_env, best_model_save_path=out, eval_freq=max(1, 50_000 // n_envs),
                        n_eval_episodes=10, deterministic=True, verbose=0)]
    print(f"training with {n_envs} parallel envs -> {out}")
    model.learn(total_timesteps=int(a.steps), callback=cbs, reset_num_timesteps=not a.resume)
    model.save(os.path.join(out, "latest"))
    if os.path.exists(os.path.join(out, "best_model.zip")):
        os.replace(os.path.join(out, "best_model.zip"), os.path.join(out, "best.zip"))
    print("done:", out)


if __name__ == "__main__":
    main()
