"""
Train a silky-smooth, slip-resistant 7 -> 32 -> 32 -> 1 Tanh PPO policy
for the WHEELTEC R1 MG310 dual-encoder balancing car.
"""
from __future__ import annotations

import os
import time
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.callbacks import EvalCallback
from stable_baselines3.common.monitor import Monitor

from env_balance_car_r1 import BalanceCarR1Env


def linear_lr_schedule(initial_lr: float, final_lr: float = 3e-5):
    def func(progress_remaining: float) -> float:
        return final_lr + progress_remaining * (initial_lr - final_lr)
    return func


def main():
    steps = 450_000
    n_envs = 8
    base_dir = os.path.dirname(os.path.abspath(__file__))
    model_dir = os.path.join(base_dir, "models_r1")
    os.makedirs(model_dir, exist_ok=True)

    train_env = make_vec_env(
        lambda: BalanceCarR1Env(domain_rand=True, max_steps=1200),
        n_envs=n_envs,
        seed=7,
    )
    eval_env = Monitor(BalanceCarR1Env(domain_rand=True, max_steps=1200))

    policy_kwargs = dict(
        activation_fn=torch.nn.Tanh,
        net_arch=dict(pi=[32, 32], vf=[64, 64]),
    )

    model = PPO(
        "MlpPolicy",
        train_env,
        learning_rate=linear_lr_schedule(3e-4, 3e-5),
        n_steps=1024,
        batch_size=256,
        n_epochs=10,
        gamma=0.99,
        gae_lambda=0.95,
        clip_range=0.2,
        ent_coef=0.001,
        policy_kwargs=policy_kwargs,
        verbose=1,
        seed=7,
        device="cpu",
    )

    eval_cb = EvalCallback(
        eval_env,
        best_model_save_path=model_dir,
        eval_freq=max(25_000 // n_envs, 1000),
        n_eval_episodes=5,
        deterministic=True,
        verbose=1,
    )

    print(f"\n=== Training R1 Encoder PPO ({steps:,} steps, {n_envs} envs, 7->32->32->1) ===")
    t0 = time.time()
    model.learn(total_timesteps=steps, callback=eval_cb, progress_bar=False)
    print(f"\n[OK] Finished in {time.time() - t0:.1f}s")
    model.save(os.path.join(model_dir, "ppo_r1_final"))


if __name__ == "__main__":
    main()
