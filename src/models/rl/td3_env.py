"""Nominal cart-pole environment for one TD3 swing-up + balance policy.

Keeps the shared MuJoCo model and base controller parameters intact.
One TD3 action lasts 10 ms; the existing base environment runs at 200 Hz.
The actuator filter is applied at each 5 ms base control step.

This module intentionally contains no LQR controller and no policy switching.
"""

from __future__ import annotations

import math
from typing import Any

import gymnasium as gym
import numpy as np
from gymnasium import spaces

from simulation import params
from simulation.env import CartPoleEnv, wrap_angle_radians

TD3_CONTROL_HZ = 100
EPISODE_SECONDS = 20.0
ACTION_FILTER_TAU_SECONDS = 0.03
CART_SPEED_SCALE = 0.7
POLE_SPEED_SCALE = 10.0
RAIL_SOFT_START_METERS = 0.28
FINAL_BALANCE_SECONDS = 5.0
UPRIGHT_TOLERANCE_RADIANS = math.radians(10)
FINAL_CART_TOLERANCE_METERS = 0.20
# Prevent learning to exploit MuJoCo's hard joint clamp at the rail endpoint.
TRACK_TERMINATION_BUFFER_METERS = 0.005


class TD3CartPoleEnv(gym.Env):
    """One-policy, continuous-action cart-pole task on fixed nominal physics.

    ``training=True`` varies initial angles using the approved 3-stage schedule.
    ``training=False`` always initializes near hanging-down for evaluation.
    The internal base environment remains at 200 Hz, preserving its encoder
    finite-difference and velocity-filter timing. The TD3 agent runs at 100 Hz.
    """

    metadata = {"render_modes": []}

    def __init__(self, training: bool = True) -> None:
        super().__init__()
        ratio = params.CONTROL_FREQUENCY_HERTZ / TD3_CONTROL_HZ
        if not math.isclose(ratio, round(ratio)) or ratio < 1:
            raise ValueError("TD3 decision frequency must divide the base control frequency")
        self._base_steps_per_action = int(round(ratio))
        self._base_dt = 1.0 / params.CONTROL_FREQUENCY_HERTZ
        self._filter_alpha = self._base_dt / (ACTION_FILTER_TAU_SECONDS + self._base_dt)
        self._base = CartPoleEnv(
            randomize_physics=False, sensor_model=True, motor_speed_limit=True
        )
        # Only change this instance's episode limit; do not change shared params.py.
        self._base._max_control_steps = round(
            EPISODE_SECONDS * params.CONTROL_FREQUENCY_HERTZ
        )
        self.action_space = spaces.Box(-1.0, 1.0, shape=(1,), dtype=np.float32)
        self.observation_space = spaces.Box(
            low=-np.inf, high=np.inf, shape=(6,), dtype=np.float32
        )
        self.training = training
        self.training_step = 0
        self._filtered_command = 0.0
        self._episode_steps = 0
        self._last_five_valid = 0
        self._first_catch_step: int | None = None
        self._max_abs_cart = 0.0
        self._start_type = "down"

    def set_training_step(self, step: int) -> None:
        """Set curriculum phase using the global learner timesteps."""
        self.training_step = max(0, int(step))

    def _start_probabilities(self) -> tuple[float, float, float]:
        if self.training_step < 250_000:
            return (0.40, 0.20, 0.40)
        if self.training_step < 750_000:
            return (0.20, 0.20, 0.60)
        return (0.10, 0.20, 0.70)

    def _draw_initial_conditions(self) -> dict[str, float]:
        rng = self.np_random
        if not self.training:
            self._start_type = "down"
            angle = math.pi + rng.uniform(-0.06, 0.06)
            cart_x = rng.uniform(-0.10, 0.10)
        else:
            upright_p, middle_p, _ = self._start_probabilities()
            draw = rng.random()
            cart_x = rng.uniform(-0.10, 0.10)
            if draw < upright_p:
                self._start_type = "upright"
                angle = rng.uniform(-0.20, 0.20)
            elif draw < upright_p + middle_p:
                self._start_type = "middle"
                # Exclude tiny near-upright and near-down regions.
                a = rng.uniform(0.35, math.pi - 0.35)
                angle = a * rng.choice([-1, 1])
            else:
                self._start_type = "down"
                angle = math.pi + rng.uniform(-0.12, 0.12)
        return {"pole_angle_radians": float(angle), "cart_position_meters": float(cart_x)}

    def _observation(self) -> np.ndarray:
        state = self._base.measured_state()
        return np.array(
            [
                state.cart_position_meters / params.CART_CENTER_TRAVEL_LIMIT_METERS,
                math.cos(state.pole_angle_radians),
                math.sin(state.pole_angle_radians),
                state.cart_velocity_meters_per_second / CART_SPEED_SCALE,
                state.pole_angular_velocity_radians_per_second / POLE_SPEED_SCALE,
                self._filtered_command,
            ],
            dtype=np.float32,
        )

    def reset(
        self, *, seed: int | None = None, options: dict[str, Any] | None = None
    ) -> tuple[np.ndarray, dict[str, Any]]:
        super().reset(seed=seed)
        self._filtered_command = 0.0
        self._episode_steps = 0
        self._last_five_valid = 0
        self._first_catch_step = None
        self._max_abs_cart = 0.0
        if options is None:
            options = self._draw_initial_conditions()
        else:
            self._start_type = "custom"
        self._base.reset(seed=seed, options=options)
        return self._observation(), {"start_type": self._start_type}

    def _reward(self, state, previous_command: float) -> float:
        angle = wrap_angle_radians(state.pole_angle_radians)
        angular_speed = state.pole_angular_velocity_radians_per_second
        height = (1.0 + math.cos(angle)) / 2.0
        upright_hold = 2.0 * height**8 * math.exp(-((angular_speed / 4.0) ** 2))
        travel = params.CART_CENTER_TRAVEL_LIMIT_METERS
        x = state.cart_position_meters
        dx = state.cart_velocity_meters_per_second
        edge_fraction = max(0.0, (abs(x) - RAIL_SOFT_START_METERS)) / (
            travel - RAIL_SOFT_START_METERS
        )
        return float(
            height + upright_hold
            - 0.15 * (x / travel) ** 2
            - 0.03 * (dx / CART_SPEED_SCALE) ** 2
            - 0.01 * self._filtered_command**2
            - 0.02 * (self._filtered_command - previous_command) ** 2
            - 0.40 * edge_fraction**2
        )

    def step(
        self, action: np.ndarray
    ) -> tuple[np.ndarray, float, bool, bool, dict[str, Any]]:
        values = np.asarray(action, dtype=np.float64).reshape(-1)
        if values.size != 1 or not np.isfinite(values[0]):
            raise ValueError("TD3 action must be one finite scalar")
        requested = float(np.clip(values[0], -1.0, 1.0))
        previous = self._filtered_command
        terminated = truncated = False
        info: dict[str, Any] = {}
        for _ in range(self._base_steps_per_action):
            self._filtered_command += self._filter_alpha * (
                requested - self._filtered_command
            )
            _, _, terminated, truncated, info = self._base.step(
                np.array([self._filtered_command], dtype=np.float32)
            )
            if terminated or truncated:
                break

        self._episode_steps += 1
        state = info["state"]
        x = state.cart_position_meters
        angle = wrap_angle_radians(state.pole_angle_radians)
        angular_speed = state.pole_angular_velocity_radians_per_second
        self._max_abs_cart = max(self._max_abs_cart, abs(x))
        # The MuJoCo joint can clamp the cart at the limit without exceeding it.
        # End the episode just inside that limit instead of rewarding a stuck cart.
        if abs(x) >= params.CART_CENTER_TRAVEL_LIMIT_METERS - TRACK_TERMINATION_BUFFER_METERS:
            terminated = True
            truncated = False
            info = dict(info)
            info["termination_reason"] = "track_limit_guard"
        within_final_region = (
            abs(angle) <= UPRIGHT_TOLERANCE_RADIANS
            and abs(x) <= FINAL_CART_TOLERANCE_METERS
        )
        if abs(angle) <= UPRIGHT_TOLERANCE_RADIANS and abs(angular_speed) < 2.0:
            if self._first_catch_step is None:
                self._first_catch_step = self._episode_steps

        # Count consecutive valid samples; 5 seconds = 500 TD3 decisions.
        self._last_five_valid = self._last_five_valid + 1 if within_final_region else 0
        reward = self._reward(state, previous)
        if terminated:
            reward -= 5.0

        required_samples = round(FINAL_BALANCE_SECONDS * TD3_CONTROL_HZ)
        success = bool(
            truncated
            and not terminated
            and self._first_catch_step is not None
            and self._last_five_valid >= required_samples
        )
        info = dict(info)
        info.update(
            {
                "start_type": self._start_type,
                "filtered_command": self._filtered_command,
                "swingup_time_seconds": (
                    None if self._first_catch_step is None
                    else self._first_catch_step / TD3_CONTROL_HZ
                ),
                "max_abs_cart_meters": self._max_abs_cart,
                "episode_success": success if (terminated or truncated) else None,
            }
        )
        return self._observation(), reward, terminated, truncated, info

    def close(self) -> None:
        self._base.close()
