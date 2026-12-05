"""Training wrappers for the swing-up policy.

Four ways to train on the hardware model:

* ``BalanceWrapper``: the policy only balances. Episodes start near upright
  and end when the pole leans past a limit; commands are low-pass filtered.
* ``RlCatchWrapper``: the policy only swings up; a trained balance policy
  takes over near upright. Both controllers are RL.
* ``ShapedRewardWrapper``: the policy swings up and balances by itself. The
  reward pays only near upright and punishes spinning through the top, and a
  share of episodes starts near upright so the policy practises balancing.
* ``LqrCatchWrapper``: the policy only swings up. Once the pole is close to
  upright an LQR controller, designed on the nominal model, takes over and
  holds it; the policy learns to deliver the pole into that capture region.
"""

from __future__ import annotations

import math
from typing import Any

import gymnasium as gym
import mujoco
import numpy as np
from scipy.linalg import solve_discrete_are

from simulation import params
from simulation.env import CartPoleEnv, CartPoleState, wrap_angle_radians

UPRIGHT_REWARD_WIDTH_RADIANS = 0.4
SPIN_PENALTY_ANGULAR_SPEED_RADIANS_PER_SECOND = 6.0
SPIN_PENALTY_SHARE = 0.5
SWING_SHAPING_WEIGHT = 0.1
NEAR_UPRIGHT_START_PROBABILITY = 0.3
NEAR_UPRIGHT_START_ANGLE_RADIANS = 0.25
NEAR_UPRIGHT_START_CART_METERS = 0.1

# Balance episodes start where the swing-up hands over (see RlCatchWrapper):
# inside its angle and angular-speed gate, with the cart moving.
BALANCE_START_ANGLE_RADIANS = 0.15
BALANCE_START_ANGULAR_SPEED_RADIANS_PER_SECOND = 2.0
BALANCE_START_CART_METERS = 0.15
BALANCE_START_CART_SPEED_METERS_PER_SECOND = 0.5
BALANCE_FALL_ANGLE_RADIANS = 0.52  # about 30 deg: the episode ends past this
# Reward lost when a balance episode ends early (pole fell or track end). About the
# discounted value of balancing on (gamma 0.999); without it longer training drifts
# the cart into the track end.
BALANCE_TERMINATION_PENALTY = 1000.0
# Weight of the previous command in the filter; 0.5 is about a 22 Hz cutoff at 200 Hz.
ACTION_SMOOTHING_PREVIOUS_WEIGHT = 0.5

LQR_STATE_WEIGHTS = (20.0, 60.0, 1.0, 2.0)
LQR_INPUT_WEIGHT = 2.0
LQR_ASSUMED_LATENCY_CONTROL_PERIODS = params.NOMINAL_LATENCY_CONTROL_PERIODS
# From rest the nominal rig recovers from ~8 deg but not 10 deg: the cart hits
# its no-load speed and then the track end. So the capture region is narrow.
CATCH_ENTER_ANGLE_RADIANS = 0.12
CATCH_ENTER_ANGULAR_SPEED_RADIANS_PER_SECOND = 1.0
CATCH_EXIT_ANGLE_RADIANS = 0.5


def shaped_reward(state: CartPoleState, force_command: float) -> float:
    """Reward that pays near upright only and punishes spinning past the top."""
    pole_angle_radians = wrap_angle_radians(state.pole_angle_radians)
    upright = math.exp(-((pole_angle_radians / UPRIGHT_REWARD_WIDTH_RADIANS) ** 2))
    spin_fraction = min(
        (
            state.pole_angular_velocity_radians_per_second
            / SPIN_PENALTY_ANGULAR_SPEED_RADIANS_PER_SECOND
        )
        ** 2,
        1.0,
    )
    swing_height = (1.0 + math.cos(pole_angle_radians)) / 2.0
    cart_position_fraction = (
        state.cart_position_meters / params.CART_CENTER_TRAVEL_LIMIT_METERS
    )
    return float(
        upright * (1.0 - SPIN_PENALTY_SHARE * spin_fraction)
        + SWING_SHAPING_WEIGHT * swing_height
        - params.CART_POSITION_PENALTY_WEIGHT * cart_position_fraction**2
        - params.FORCE_PENALTY_WEIGHT * force_command**2
    )


class ShapedRewardWrapper(gym.Wrapper):
    """Replace the reward and start some episodes near upright."""

    def __init__(self, environment: CartPoleEnv, near_upright_start_probability: float):
        super().__init__(environment)
        self._near_upright_start_probability = near_upright_start_probability

    def reset(self, *, seed: int | None = None, options: dict[str, Any] | None = None):
        if options is None and self._near_upright_start_probability > 0.0:
            # Draw from the wrapped env's generator after seeding it.
            self.env.reset(seed=seed)
            seed = None
            generator = self.env.unwrapped.np_random
            if generator.uniform() < self._near_upright_start_probability:
                options = {
                    "pole_angle_radians": float(
                        generator.uniform(
                            -NEAR_UPRIGHT_START_ANGLE_RADIANS,
                            NEAR_UPRIGHT_START_ANGLE_RADIANS,
                        )
                    ),
                    "cart_position_meters": float(
                        generator.uniform(
                            -NEAR_UPRIGHT_START_CART_METERS,
                            NEAR_UPRIGHT_START_CART_METERS,
                        )
                    ),
                }
        return self.env.reset(seed=seed, options=options)

    def step(self, action):
        observation, _, terminated, truncated, info = self.env.step(action)
        force_command = float(np.clip(np.asarray(action, dtype=float).reshape(-1)[0], -1, 1))
        reward = shaped_reward(info["state"], force_command)
        return observation, reward, terminated, truncated, info


class BalanceWrapper(gym.Wrapper):
    """Start near upright, end the episode when the pole falls, smooth commands.

    The firmware must apply the same filter to the policy output:
    command = previous_weight * previous_command + (1 - previous_weight) * action.
    """

    def __init__(self, environment: CartPoleEnv):
        super().__init__(environment)
        self._smoothed_command = 0.0

    def reset(self, *, seed: int | None = None, options: dict[str, Any] | None = None):
        self._smoothed_command = 0.0
        if options is None:
            # Seed first so the start draw comes from the episode's own generator.
            self.env.reset(seed=seed)
            seed = None
            generator = self.env.unwrapped.np_random
            options = {
                "pole_angle_radians": float(
                    generator.uniform(-BALANCE_START_ANGLE_RADIANS, BALANCE_START_ANGLE_RADIANS)
                ),
                "cart_position_meters": float(
                    generator.uniform(-BALANCE_START_CART_METERS, BALANCE_START_CART_METERS)
                ),
                "pole_angular_velocity_radians_per_second": float(
                    generator.uniform(
                        -BALANCE_START_ANGULAR_SPEED_RADIANS_PER_SECOND,
                        BALANCE_START_ANGULAR_SPEED_RADIANS_PER_SECOND,
                    )
                ),
                "cart_velocity_meters_per_second": float(
                    generator.uniform(
                        -BALANCE_START_CART_SPEED_METERS_PER_SECOND,
                        BALANCE_START_CART_SPEED_METERS_PER_SECOND,
                    )
                ),
            }
        return self.env.reset(seed=seed, options=options)

    def step(self, action):
        requested_command = float(np.clip(np.asarray(action, dtype=float).reshape(-1)[0], -1, 1))
        self._smoothed_command = (
            ACTION_SMOOTHING_PREVIOUS_WEIGHT * self._smoothed_command
            + (1.0 - ACTION_SMOOTHING_PREVIOUS_WEIGHT) * requested_command
        )
        observation, _, terminated, truncated, info = self.env.step(
            np.array([self._smoothed_command], dtype=np.float32)
        )
        state = info["state"]
        if abs(wrap_angle_radians(state.pole_angle_radians)) > BALANCE_FALL_ANGLE_RADIANS:
            terminated = True
            info["termination_reason"] = "pole_fell"
        reward = shaped_reward(state, self._smoothed_command)
        if terminated:
            reward -= BALANCE_TERMINATION_PENALTY
        return observation, reward, terminated, truncated, info


RL_CATCH_ENTER_ANGLE_RADIANS = 0.15
RL_CATCH_ENTER_ANGULAR_SPEED_RADIANS_PER_SECOND = 2.0


class RlCatchWrapper(gym.Wrapper):
    """The policy swings up; a trained balance policy takes over near upright.

    Both controllers are RL. The balance policy sees the same observation and
    its commands go through the same filter as in ``BalanceWrapper``.
    """

    def __init__(self, environment: CartPoleEnv, balance_policy_path: str):
        super().__init__(environment)
        # Imported here so the CI tests of the other wrappers do not need torch.
        import torch
        from stable_baselines3 import PPO

        from rl.policy_io import load_policy_weights

        torch.set_num_threads(1)
        self._balance_policy = load_policy_weights(
            PPO("MlpPolicy", BalanceWrapper(CartPoleEnv()), device="cpu"), balance_policy_path
        )
        self._observation = None
        self._smoothed_command = 0.0
        self.engaged = False

    def reset(self, *, seed: int | None = None, options: dict[str, Any] | None = None):
        self.engaged = False
        self._smoothed_command = 0.0
        self._observation, info = self.env.reset(seed=seed, options=options)
        return self._observation, info

    def step(self, action):
        measured_state = self.env.unwrapped.measured_state()
        pole_angle_radians = abs(wrap_angle_radians(measured_state.pole_angle_radians))
        angular_speed = abs(measured_state.pole_angular_velocity_radians_per_second)
        if (
            not self.engaged
            and pole_angle_radians < RL_CATCH_ENTER_ANGLE_RADIANS
            and angular_speed < RL_CATCH_ENTER_ANGULAR_SPEED_RADIANS_PER_SECOND
        ):
            self.engaged = True
            self._smoothed_command = float(self._observation[-1])
        elif self.engaged and pole_angle_radians > BALANCE_FALL_ANGLE_RADIANS:
            self.engaged = False
        if self.engaged:
            balance_action, _ = self._balance_policy.predict(self._observation, deterministic=True)
            balance_command = float(np.clip(balance_action[0], -1, 1))
            self._smoothed_command = (
                ACTION_SMOOTHING_PREVIOUS_WEIGHT * self._smoothed_command
                + (1.0 - ACTION_SMOOTHING_PREVIOUS_WEIGHT) * balance_command
            )
            force_command = self._smoothed_command
        else:
            force_command = float(np.clip(np.asarray(action, dtype=float).reshape(-1)[0], -1, 1))
        self._observation, _, terminated, truncated, info = self.env.step(
            np.array([force_command], dtype=np.float32)
        )
        info["balance_policy_engaged"] = self.engaged
        reward = shaped_reward(info["state"], force_command)
        return self._observation, reward, terminated, truncated, info


def nominal_linear_model() -> tuple[np.ndarray, np.ndarray]:
    """Discrete model of the nominal rig over one control period, friction off.

    State is [cart position, pole angle, cart velocity, pole angular velocity];
    the input is the normalized force command (the policy action).
    """
    environment = CartPoleEnv(sensor_model=False)
    model, data = environment.model, environment.data
    model.dof_frictionloss[:] = 0.0
    mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)
    state_size = 2 * model.nv
    transition = np.zeros((state_size, state_size))
    input_matrix = np.zeros((state_size, model.nu))
    # Finite-difference linearization does not support RK4.
    model.opt.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    mujoco.mjd_transitionFD(model, data, 1e-6, True, transition, input_matrix, None, None)
    substeps = round(1.0 / params.CONTROL_FREQUENCY_HERTZ / model.opt.timestep)
    control_transition = np.linalg.matrix_power(transition, substeps)
    control_input = sum(
        np.linalg.matrix_power(transition, power) @ input_matrix for power in range(substeps)
    )
    environment.close()
    return control_transition, control_input


def lqr_gain_with_latency(latency_control_periods: int) -> np.ndarray:
    """LQR gain on the state augmented with the commands still in flight."""
    transition, control_input = nominal_linear_model()
    state_size = transition.shape[0]
    augmented_size = state_size + latency_control_periods
    if latency_control_periods == 0:
        augmented_transition, augmented_input = transition, control_input
    else:
        augmented_transition = np.zeros((augmented_size, augmented_size))
        augmented_input = np.zeros((augmented_size, 1))
        augmented_transition[:state_size, :state_size] = transition
        augmented_transition[:state_size, state_size : state_size + 1] = control_input
        for queue_index in range(latency_control_periods - 1):
            augmented_transition[state_size + queue_index, state_size + queue_index + 1] = 1.0
        augmented_input[augmented_size - 1, 0] = 1.0
    state_cost = np.diag(list(LQR_STATE_WEIGHTS) + [0.0] * latency_control_periods)
    input_cost = np.array([[LQR_INPUT_WEIGHT]])
    riccati = solve_discrete_are(augmented_transition, augmented_input, state_cost, input_cost)
    return np.linalg.solve(
        input_cost + augmented_input.T @ riccati @ augmented_input,
        augmented_input.T @ riccati @ augmented_transition,
    )


class LqrCatchController:
    """Holds the pole upright with LQR once it enters the capture region."""

    def __init__(self, latency_control_periods: int = LQR_ASSUMED_LATENCY_CONTROL_PERIODS):
        self._latency_control_periods = latency_control_periods
        self._gain = lqr_gain_with_latency(latency_control_periods)
        self.reset()

    def reset(self) -> None:
        self._commands_in_flight = [0.0] * self._latency_control_periods
        self.engaged = False

    def update_mode(self, measured_state: CartPoleState) -> bool:
        """Engage near upright, release when the pole falls away; return engaged."""
        pole_angle_radians = wrap_angle_radians(measured_state.pole_angle_radians)
        angular_speed = abs(measured_state.pole_angular_velocity_radians_per_second)
        if (
            not self.engaged
            and abs(pole_angle_radians) < CATCH_ENTER_ANGLE_RADIANS
            and angular_speed < CATCH_ENTER_ANGULAR_SPEED_RADIANS_PER_SECOND
        ):
            self.engaged = True
        elif self.engaged and abs(pole_angle_radians) > CATCH_EXIT_ANGLE_RADIANS:
            self.engaged = False
        return self.engaged

    def command(self, measured_state: CartPoleState) -> float:
        """Normalized force command from the LQR law."""
        augmented_state = np.array(
            [
                measured_state.cart_position_meters,
                wrap_angle_radians(measured_state.pole_angle_radians),
                measured_state.cart_velocity_meters_per_second,
                measured_state.pole_angular_velocity_radians_per_second,
                *self._commands_in_flight,
            ]
        )
        return float(np.clip(-(self._gain @ augmented_state)[0], -1.0, 1.0))

    def record_sent_command(self, force_command: float) -> None:
        """Remember what was sent so the latency queue in the model stays right."""
        if self._latency_control_periods:
            self._commands_in_flight = self._commands_in_flight[1:] + [force_command]


class LqrCatchWrapper(gym.Wrapper):
    """The policy swings up; LQR takes over inside the capture region."""

    def __init__(self, environment: CartPoleEnv):
        super().__init__(environment)
        self.controller = LqrCatchController()

    def reset(self, *, seed: int | None = None, options: dict[str, Any] | None = None):
        self.controller.reset()
        return self.env.reset(seed=seed, options=options)

    def step(self, action):
        measured_state = self.env.unwrapped.measured_state()
        if self.controller.update_mode(measured_state):
            force_command = self.controller.command(measured_state)
        else:
            force_command = float(np.clip(np.asarray(action, dtype=float).reshape(-1)[0], -1, 1))
        self.controller.record_sent_command(force_command)
        observation, _, terminated, truncated, info = self.env.step(
            np.array([force_command], dtype=np.float32)
        )
        info["lqr_engaged"] = self.controller.engaged
        reward = shaped_reward(info["state"], force_command)
        return observation, reward, terminated, truncated, info
