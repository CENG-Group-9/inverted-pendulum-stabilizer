"""TD3 swing-up and S10 stabilization in the shared 200 Hz demo."""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np

from rl.td3_env import (
    ACTION_FILTER_TAU_SECONDS, CART_SPEED_SCALE, POLE_SPEED_SCALE,
    TD3_CONTROL_HZ, TRACK_TERMINATION_BUFFER_METERS,
)
from simulation import params
from simulation.env import wrap_angle_radians


class Td3DemoController:
    def __init__(self, models_dir=None):
        import torch
        from stable_baselines3 import TD3

        torch.set_num_threads(1)
        directory = Path(models_dir) if models_dir else (
            Path(__file__).resolve().parent / "policies"
        )
        self.swing = TD3.load(str(directory / "td3_425000.zip"), device="cpu")
        self.balance = TD3.load(str(directory / "td3_400000.zip"), device="cpu")
        if (self.swing.num_timesteps, self.balance.num_timesteps) != (425000, 400000):
            raise ValueError("Unexpected TD3 checkpoint timestep count")
        if any(m.observation_space.shape != (6,) or m.action_space.shape != (1,)
               for m in (self.swing, self.balance)):
            raise ValueError("Unexpected TD3 observation/action dimensions")
        hz = params.CONTROL_FREQUENCY_HERTZ
        if hz != 200 or TD3_CONTROL_HZ != 100:
            raise ValueError("Expected 200 Hz base and 100 Hz TD3 control")
        dt = 1.0 / hz
        self.alpha = dt / (ACTION_FILTER_TAU_SECONDS + dt)
        self.reset()

    def reset(self):
        self.engaged = False
        self.filtered = 0.0
        self.requested = 0.0
        self.ticks = 0
        self.swing_ticks = 0
        self.loss_ticks = 0
        self.recoveries = 0
        self.failure_reason = None

    @property
    def phase(self):
        if self.failure_reason:
            return self.failure_reason
        if self.engaged:
            return "S10 stabilization"
        return "TD3 recovery" if self.recoveries else "TD3 swing-up"

    def command(self, env, target_cart_position_meters=0.0):
        # After switching controllers or a manual jog, start from the actual command.
        previous = float(env._previous_action)
        if self.ticks == 0 or abs(previous - self.filtered) > 1e-6:
            self.filtered = previous
        if self.failure_reason:
            return 0.0
        if self.ticks % 2 == 0:
            s = env.measured_state()
            theta = wrap_angle_radians(s.pole_angle_radians)
            omega = s.pole_angular_velocity_radians_per_second
            obs = np.array([
                s.cart_position_meters / params.CART_CENTER_TRAVEL_LIMIT_METERS,
                math.cos(s.pole_angle_radians), math.sin(s.pole_angle_radians),
                s.cart_velocity_meters_per_second / CART_SPEED_SCALE,
                omega / POLE_SPEED_SCALE, self.filtered,
            ], dtype=np.float32)
            if not self.engaged:
                if abs(theta) <= math.radians(10) and abs(omega) < 2.0:
                    self.engaged = True
                    self.loss_ticks = 0
                elif self.swing_ticks >= 20 * TD3_CONTROL_HZ:
                    self.failure_reason = "recovery_timeout" if self.recoveries else "swing_up_timeout"
                    return 0.0
            else:
                self.loss_ticks = self.loss_ticks + 1 if abs(theta) >= math.radians(25) else 0
                if abs(theta) >= math.radians(45) or self.loss_ticks >= 10:
                    if self.recoveries >= 3:
                        self.failure_reason = "recovery_limit"
                        return 0.0
                    self.engaged = False
                    self.recoveries += 1
                    self.swing_ticks = self.loss_ticks = 0
            if self.engaged:
                # Exact S10 relative-position and mirror transformation.
                goal = np.float32(target_cart_position_meters / params.CART_CENTER_TRAVEL_LIMIT_METERS)
                obs[0] = np.clip(obs[0] - goal, -1.0, 1.0)
                mirrored = obs * np.array([-1, 1, -1, -1, -1, -1], dtype=np.float32)
                actions, _ = self.balance.predict(np.stack([obs, mirrored]), deterministic=True)
                self.requested = float(np.clip(0.5 * (actions[0, 0] - actions[1, 0]), -1.0, 1.0))
            else:
                action, _ = self.swing.predict(obs, deterministic=True)
                self.requested = float(np.clip(action[0], -1.0, 1.0))
                self.swing_ticks += 1
        self.filtered += self.alpha * (self.requested - self.filtered)
        self.ticks += 1
        return float(np.float32(self.filtered))

    def termination_reason(self, env):
        if self.failure_reason:
            return self.failure_reason
        if abs(env.state().cart_position_meters) >= (
            params.CART_CENTER_TRAVEL_LIMIT_METERS - TRACK_TERMINATION_BUFFER_METERS
        ):
            return "track_limit_guard"
        return None
