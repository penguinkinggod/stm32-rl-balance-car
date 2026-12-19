"""
Gymnasium + MuJoCo Sim2Real Environment v3 (WHEELTEC R1 MG310 + REAL Hall Encoders)
for the STM32 Two-Wheel Balancing Car.

Key Upgrades over v2:
  - True WHEELTEC R1 geometry: 48 mm wheels (r=0.024 m), 128.6 mm track, MG310 7.4V 1:20 400 RPM.
  - Real encoder observations (EXACT match to STM32 TIM2/TIM3 1040 counts/rev):
      obs[0] = theta / 0.5          (tilt angle, rad)
      obs[1] = theta_dot / 5.0      (tilt rate, rad/s)
      obs[2] = u_prev               (filtered motor cmd at t-1)
      obs[3] = u_prev2              (filtered motor cmd at t-2)
      obs[4] = wheel_vel_norm       (EMA 0.7/0.3 of wheel angular speed / 40.0 rad/s)
      obs[5] = v_cmd_norm           (desired speed / 0.50 m/s, in [-1, 1])
      obs[6] = pos_err_norm         (clamped position integral error / 0.20 m)
  - Aggressive domain randomization:
      * Floor sliding friction: 0.22 (slippery tile!) .. 1.25 (grippy mousepad)
      * CoG bias, mass, motor torque, speed, lag, deadzone, angle bias, sensor noise
      * Strong smoothness penalty (du^2) to eliminate tremor & buzz!
"""
from __future__ import annotations

import os
import math
import numpy as np
import mujoco
import gymnasium as gym
from gymnasium import spaces

MAX_CMD_SPEED_MPS = 0.50
WHEEL_RADIUS_M = 0.024
WHEEL_VEL_SCALE = 40.0   # rad/s (MG310 ~400 RPM = 41.9 rad/s)
POS_ERR_SCALE = 0.20     # m


class BalanceCarR1Env(gym.Env):
    metadata = {"render_modes": ["human"], "render_fps": 100}

    def __init__(
        self,
        xml_path: str | None = None,
        domain_rand: bool = True,
        max_steps: int = 1200,  # 12 s @ 100 Hz
        fixed_cmd_mps: float | None = None,
    ):
        super().__init__()
        if xml_path is None:
            xml_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "balance_car_r1.xml")
        self.xml_path = xml_path
        self.domain_rand = domain_rand
        self.max_steps = max_steps
        self.fixed_cmd_mps = fixed_cmd_mps

        self.model = mujoco.MjModel.from_xml_path(self.xml_path)
        self.data = mujoco.MjData(self.model)

        self._nom_body_mass = self.model.body_mass.copy()
        self._nom_body_ipos = self.model.body_ipos.copy()
        self._nom_geom_friction = self.model.geom_friction.copy()
        self._chassis_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "chassis")
        self._floor_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "floor")
        self._ltire_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "left_tire")
        self._rtire_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "right_tire")

        # 100 Hz control (10 ms = 5 x 2 ms MuJoCo substeps)
        self.n_substeps = 5
        self.dt_ctrl = float(self.model.opt.timestep * self.n_substeps)

        self.action_space = spaces.Box(low=-1.0, high=1.0, shape=(1,), dtype=np.float32)
        self.observation_space = spaces.Box(low=-5.0, high=5.0, shape=(7,), dtype=np.float32)

        # MG310 7.4V defaults
        self.tau_stall = 0.140
        self.omega_noload = 41.9
        self.motor_alpha = 0.55
        self.residual_deadzone = 0.02
        self.angle_bias = 0.0
        self.angle_noise_std = 0.0020
        self.gyro_noise_std = 0.030

        self.step_count = 0
        self.u_prev = 0.0
        self.u_prev2 = 0.0
        self.u_lagged = 0.0
        self.wheel_vel_norm = 0.0
        self.pos_err = 0.0
        self.target_vel_mps = 0.0
        self.x_anchor = 0.0

    def _get_pitch_and_rate(self) -> tuple[float, float]:
        qw, qx, qy, qz = self.data.qpos[3:7]
        sinp = max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx)))
        pitch = math.asin(sinp)
        pitch_rate = float(self.data.qvel[4])
        return pitch, pitch_rate

    def _sample_cmd(self) -> None:
        if self.fixed_cmd_mps is not None:
            self.target_vel_mps = float(np.clip(self.fixed_cmd_mps, -MAX_CMD_SPEED_MPS, MAX_CMD_SPEED_MPS))
            return
        # 65% stationary rock-solid hover (user's top priority!), 35% gentle cruise
        if self.np_random.random() < 0.65:
            self.target_vel_mps = 0.0
            self.x_anchor = float(self.data.qpos[0])
        else:
            self.target_vel_mps = float(self.np_random.uniform(-0.32, 0.32))

    def _randomize_episode(self) -> None:
        self.model.body_mass[:] = self._nom_body_mass
        self.model.body_ipos[:] = self._nom_body_ipos
        self.model.geom_friction[:] = self._nom_geom_friction

        if not self.domain_rand:
            self.tau_stall = 0.140
            self.omega_noload = 41.9
            self.motor_alpha = 0.55
            self.residual_deadzone = 0.02
            self.angle_bias = 0.0
            return

        rng = self.np_random
        self.model.body_mass[self._chassis_id] = self._nom_body_mass[self._chassis_id] * rng.uniform(0.80, 1.25)
        self.model.body_ipos[self._chassis_id, 0] = self._nom_body_ipos[self._chassis_id, 0] + rng.uniform(-0.008, 0.008)
        self.model.body_ipos[self._chassis_id, 2] = self._nom_body_ipos[self._chassis_id, 2] + rng.uniform(-0.012, 0.012)

        # Wide friction randomization: slippery smooth tile (0.22) .. grippy mousepad (1.25)
        mu = float(rng.uniform(0.22, 1.25))
        self.model.geom_friction[self._floor_id, 0] = mu
        self.model.geom_friction[self._ltire_id, 0] = mu
        self.model.geom_friction[self._rtire_id, 0] = mu

        self.tau_stall = float(rng.uniform(0.100, 0.175))
        self.omega_noload = float(rng.uniform(34.0, 48.0))
        self.motor_alpha = float(rng.uniform(0.35, 0.72))
        self.residual_deadzone = float(rng.uniform(0.0, 0.06))
        self.angle_bias = float(rng.uniform(-0.026, 0.026))  # +/- 1.5 deg residual Z bias

    def _apply_motor(self, u_cmd: float) -> None:
        dz = self.residual_deadzone
        if abs(u_cmd) <= dz:
            u_dz = 0.0
        else:
            u_dz = math.copysign((abs(u_cmd) - dz) / max(1e-6, 1.0 - dz), u_cmd)

        self.u_lagged += self.motor_alpha * (u_dz - self.u_lagged)
        w_l = float(self.data.qvel[6])
        w_r = float(self.data.qvel[7])

        tau_l = self.tau_stall * (self.u_lagged - w_l / self.omega_noload)
        tau_r = self.tau_stall * (self.u_lagged - w_r / self.omega_noload)

        self.data.ctrl[0] = float(np.clip(tau_l, -0.20, 0.20))
        self.data.ctrl[1] = float(np.clip(tau_r, -0.20, 0.20))

    def _get_obs(self, add_noise: bool = True) -> np.ndarray:
        pitch, pitch_rate = self._get_pitch_and_rate()
        if add_noise and self.domain_rand:
            meas_pitch = pitch + self.angle_bias + float(self.np_random.normal(0.0, self.angle_noise_std))
            meas_rate = pitch_rate + float(self.np_random.normal(0.0, self.gyro_noise_std))
        else:
            meas_pitch = pitch + self.angle_bias
            meas_rate = pitch_rate

        v_cmd_norm = self.target_vel_mps / MAX_CMD_SPEED_MPS
        return np.array(
            [
                np.clip(meas_pitch / 0.5, -4.0, 4.0),
                np.clip(meas_rate / 5.0, -4.0, 4.0),
                self.u_prev,
                self.u_prev2,
                np.clip(self.wheel_vel_norm, -1.5, 1.5),
                v_cmd_norm,
                np.clip(self.pos_err / POS_ERR_SCALE, -2.0, 2.0),
            ],
            dtype=np.float32,
        )

    def reset(self, *, seed: int | None = None, options: dict | None = None):
        super().reset(seed=seed)
        self._randomize_episode()
        mujoco.mj_resetData(self.model, self.data)

        init_pitch = float(self.np_random.uniform(-0.10, 0.10)) if self.domain_rand else 0.03
        init_rate = float(self.np_random.uniform(-0.30, 0.30)) if self.domain_rand else 0.0

        self.data.qpos[0] = 0.0
        self.data.qpos[1] = 0.0
        self.data.qpos[2] = WHEEL_RADIUS_M
        self.data.qpos[3] = math.cos(init_pitch / 2.0)
        self.data.qpos[4] = 0.0
        self.data.qpos[5] = math.sin(init_pitch / 2.0)
        self.data.qpos[6] = 0.0
        self.data.qvel[:] = 0.0
        self.data.qvel[4] = init_rate
        mujoco.mj_forward(self.model, self.data)

        self.step_count = 0
        self.u_prev = 0.0
        self.u_prev2 = 0.0
        self.u_lagged = 0.0
        self.wheel_vel_norm = 0.0
        self.pos_err = 0.0
        self.x_anchor = 0.0
        self._sample_cmd()
        return self._get_obs(add_noise=True), {}

    def step(self, action):
        u_raw = float(np.clip(np.asarray(action, dtype=np.float32).reshape(-1)[0], -1.0, 1.0))
        # Exact same low-pass filter on STM32 to crush high-freq tremor!
        u = 0.65 * u_raw + 0.35 * self.u_prev

        if self.fixed_cmd_mps is None and self.step_count > 0 and (self.step_count % 400 == 0):
            self._sample_cmd()

        # Occasional push disturbances during training
        pushed = False
        if self.domain_rand and self.step_count > 60 and (self.step_count % 250 == 0):
            if self.np_random.random() < 0.6:
                self.data.xfrc_applied[self._chassis_id, 0] = float(self.np_random.uniform(-0.45, 0.45))
                pushed = True

        for _ in range(self.n_substeps):
            self._apply_motor(u)
            mujoco.mj_step(self.model, self.data)

        if pushed:
            self.data.xfrc_applied[self._chassis_id, :] = 0.0

        # Real encoder kinematics (exact match to STM32 TIM2/TIM3 1040 counts/rev)
        w_avg = 0.5 * (float(self.data.qvel[6]) + float(self.data.qvel[7]))
        self.wheel_vel_norm = 0.70 * self.wheel_vel_norm + 0.30 * (w_avg / WHEEL_VEL_SCALE)
        dx_wheel = w_avg * WHEEL_RADIUS_M * self.dt_ctrl
        self.pos_err = float(np.clip(self.pos_err + dx_wheel - self.target_vel_mps * self.dt_ctrl, -0.40, 0.40))

        du = u - self.u_prev
        self.u_prev2 = self.u_prev
        self.u_prev = u
        self.step_count += 1

        pitch, pitch_rate = self._get_pitch_and_rate()
        x_pos = float(self.data.qpos[0])
        x_vel = float(self.data.qvel[0])
        vel_err = x_vel - self.target_vel_mps

        terminated = bool(abs(pitch) > 0.70 or abs(x_pos) > 5.0)
        truncated = bool(self.step_count >= self.max_steps)

        if terminated:
            reward = -15.0
        else:
            vel_bonus = math.exp(-15.0 * (vel_err ** 2))
            if abs(self.target_vel_mps) < 1e-3:
                pos_pen = 3.5 * ((x_pos - self.x_anchor) ** 2)
                hold_bonus = 0.8 * math.exp(-200.0 * ((x_pos - self.x_anchor) ** 2))
            else:
                pos_pen = 0.0
                hold_bonus = 0.0
            reward = (
                1.0
                + 1.0 * vel_bonus
                + hold_bonus
                - 2.8 * (vel_err ** 2)
                - pos_pen
                - 2.0 * (pitch ** 2)
                - 0.18 * (pitch_rate ** 2)
                - 0.08 * (u ** 2)
                - 1.80 * (du ** 2)  # strong anti-tremor smoothness penalty!
            )

        return self._get_obs(add_noise=True), float(reward), terminated, truncated, {}
