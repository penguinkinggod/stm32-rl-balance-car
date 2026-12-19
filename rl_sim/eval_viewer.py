"""
Interactive 3D MuJoCo Viewer v2 (Hover + Smooth Forward Cruise + Reverse Demo).

Usage:
  python eval_viewer.py --mode ppo                  # Auto demo: hover -> forward cruise -> brake -> reverse!
  python eval_viewer.py --mode ppo --vel 0.25       # Continuous smooth forward cruise at 0.25 m/s
  python eval_viewer.py --mode ppo --vel 0.0        # Stationary hover
  python eval_viewer.py --mode pd  --vel 0.25       # Compare with PD + virtual-velocity controller

Tip inside MuJoCo 3D window:
  - Hold Ctrl + Right-Click drag on the blue car to PUSH it and watch it recover!
  - Press Backspace to reset, Space to pause/resume
"""
from __future__ import annotations

import argparse
import os
import time
import numpy as np
import mujoco
import mujoco.viewer

from env_balance_car import BalanceCarEnv, MAX_CMD_SPEED_MPS


def pd_virtual_vel_action(obs: np.ndarray) -> float:
    """Encoder-free PD + virtual velocity tracking baseline."""
    theta = float(obs[0]) * 0.5       # rad
    theta_dot = float(obs[1]) * 5.0   # rad/s
    v_virt = float(obs[4])            # virtual speed proxy
    v_cmd_norm = float(obs[5])        # desired speed / MAX_CMD_SPEED_MPS
    v_int = float(obs[6])             # slow tracking error integral

    # Tilt forward slightly to cruise forward, tilt back to brake/reverse
    v_err = v_virt - 0.60 * v_cmd_norm
    theta_target = -0.22 * v_err - 0.30 * v_int + 0.04 * v_cmd_norm
    u = 9.0 * (theta - theta_target) + 0.95 * theta_dot
    return float(np.clip(u, -1.0, 1.0))


def auto_demo_velocity(t_sec: float) -> tuple[float, str]:
    """16-second repeating showcase: Hover -> Forward Cruise -> Brake/Hover -> Reverse."""
    t = t_sec % 16.0
    if t < 3.5:
        return 0.0, "HOVER"
    elif t < 9.5:
        return 0.25, "CRUISE FORWARD (+0.25 m/s)"
    elif t < 12.0:
        return 0.0, "BRAKE & HOVER"
    else:
        return -0.20, "REVERSE (-0.20 m/s)"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=["pd", "ppo"], default="ppo")
    parser.add_argument("--vel", type=str, default="auto",
                        help="Target velocity in m/s (e.g. 0.0, 0.25, -0.20) or 'auto' demo")
    parser.add_argument("--model", type=str, default=None, help="Path to SB3 .zip model")
    parser.add_argument("--rand", action="store_true", help="Enable Sim2Real domain randomization + pushes")
    args = parser.parse_args()

    fixed_vel = None if args.vel == "auto" else float(args.vel)
    env = BalanceCarEnv(domain_rand=args.rand, max_steps=100_000, fixed_cmd_mps=(fixed_vel if fixed_vel is not None else 0.0))

    ppo_model = None
    if args.mode == "ppo":
        from stable_baselines3 import PPO
        base_dir = os.path.dirname(os.path.abspath(__file__))
        candidates = [
            args.model,
            os.path.join(base_dir, "models", "best_model.zip"),
            os.path.join(base_dir, "models", "ppo_balance_car_final.zip"),
        ]
        model_path = next((p for p in candidates if p and os.path.exists(p)), None)
        if model_path is None:
            raise FileNotFoundError("No trained PPO model found! Run 'python train_ppo.py' first.")
        print(f"[OK] Loading PPO policy: {model_path}")
        ppo_model = PPO.load(model_path, device="cpu")
    else:
        print("[OK] Running built-in PD + Virtual Velocity controller.")

    print("Tip: Hold Ctrl + Right-Click drag on the blue car to PUSH it!")

    obs, _ = env.reset(seed=0)
    with mujoco.viewer.launch_passive(env.model, env.data) as viewer:
        viewer.cam.lookat[:] = [0.0, 0.0, 0.06]
        viewer.cam.distance = 0.60
        viewer.cam.azimuth = 130
        viewer.cam.elevation = -20

        step = 0
        last_phase = ""
        while viewer.is_running():
            t_start = time.perf_counter()
            t_sec = step * env.dt_ctrl

            if args.vel == "auto":
                v_tgt, phase = auto_demo_velocity(t_sec)
                env.set_target_velocity(v_tgt)
                if phase != last_phase:
                    print(f"\n>>> [t={t_sec:5.1f}s] Phase: {phase}")
                    last_phase = phase
                # Refresh obs[5] so action immediately sees the new command
                obs[5] = np.float32(env.target_vel_mps / MAX_CMD_SPEED_MPS)
            else:
                env.set_target_velocity(fixed_vel)
                obs[5] = np.float32(env.target_vel_mps / MAX_CMD_SPEED_MPS)

            if args.mode == "ppo":
                action, _ = ppo_model.predict(obs, deterministic=True)
                u = float(action[0])
            else:
                u = pd_virtual_vel_action(obs)

            obs, reward, terminated, truncated, info = env.step(np.array([u], dtype=np.float32))
            step += 1

            # Smoothly follow the car along the black track line
            viewer.cam.lookat[0] = float(env.data.qpos[0])
            viewer.sync()

            if step % 50 == 0:
                print(
                    f"t={t_sec:5.1f}s | cmd={info['v_cmd']:+.2f} vel={info['x_vel']:+.2f} m/s | "
                    f"pitch={info['pitch_deg']:+5.2f} deg | x={info['x_pos']:+5.2f} m | u={env.u_prev:+.2f}"
                )

            if terminated or truncated:
                print(f"--- Reset (pitch={info['pitch_deg']:+.1f} deg, x={info['x_pos']:+.2f} m) ---")
                obs, _ = env.reset()
                step = 0
                last_phase = ""

            dt_sleep = env.dt_ctrl - (time.perf_counter() - t_start)
            if dt_sleep > 0:
                time.sleep(dt_sleep)


if __name__ == "__main__":
    main()
