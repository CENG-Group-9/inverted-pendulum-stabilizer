"""Tests for the RL training wrappers (no torch needed)."""

import math

import numpy as np

from rl.wrappers import LqrCatchWrapper, ShapedRewardWrapper
from simulation.env import CartPoleEnv, wrap_angle_radians


def test_shaped_wrapper_same_seed_gives_same_episode():
    first = ShapedRewardWrapper(CartPoleEnv(randomize_physics=True), 0.3)
    second = ShapedRewardWrapper(CartPoleEnv(randomize_physics=True), 0.3)
    for seed in range(5):
        first_observation, _ = first.reset(seed=seed)
        second_observation, _ = second.reset(seed=seed)
        np.testing.assert_array_equal(first_observation, second_observation)


def test_shaped_wrapper_starts_some_episodes_near_upright():
    wrapper = ShapedRewardWrapper(CartPoleEnv(), 0.5)
    near_upright_starts = 0
    for seed in range(20):
        wrapper.reset(seed=seed)
        pole_angle_radians = wrap_angle_radians(wrapper.unwrapped.state().pole_angle_radians)
        near_upright_starts += abs(pole_angle_radians) < 0.3
    assert 0 < near_upright_starts < 20


def test_lqr_catch_holds_the_nominal_rig():
    wrapper = LqrCatchWrapper(CartPoleEnv())
    wrapper.reset(seed=0, options={"pole_angle_radians": 0.05, "cart_position_meters": 0.0})
    for _ in range(1000):
        _, _, terminated, _, info = wrapper.step(np.array([0.0]))
        assert not terminated
    assert info["lqr_engaged"]
    assert abs(wrap_angle_radians(info["state"].pole_angle_radians)) < math.radians(5)


def test_balance_wrapper_starts_near_upright_and_ends_on_a_fall():
    from rl.wrappers import BALANCE_FALL_ANGLE_RADIANS, BALANCE_START_ANGLE_RADIANS, BalanceWrapper

    wrapper = BalanceWrapper(CartPoleEnv())
    for seed in range(5):
        wrapper.reset(seed=seed)
        pole_angle_radians = wrap_angle_radians(wrapper.unwrapped.state().pole_angle_radians)
        assert abs(pole_angle_radians) <= BALANCE_START_ANGLE_RADIANS
    wrapper.reset(seed=0, options={"pole_angle_radians": 0.4, "cart_position_meters": 0.0})
    for _ in range(400):
        _, _, terminated, _, info = wrapper.step(np.array([0.0]))
        if terminated:
            break
    assert terminated and info["termination_reason"] == "pole_fell"
    assert abs(wrap_angle_radians(info["state"].pole_angle_radians)) > BALANCE_FALL_ANGLE_RADIANS


def test_balance_wrapper_starts_inside_the_swing_up_hand_over_gate():
    from rl.wrappers import (
        BALANCE_START_ANGULAR_SPEED_RADIANS_PER_SECOND,
        BALANCE_START_CART_SPEED_METERS_PER_SECOND,
        RL_CATCH_ENTER_ANGLE_RADIANS,
        RL_CATCH_ENTER_ANGULAR_SPEED_RADIANS_PER_SECOND,
        BalanceWrapper,
    )

    wrapper = BalanceWrapper(CartPoleEnv(randomize_physics=True))
    moving_starts = 0
    for seed in range(20):
        wrapper.reset(seed=seed)
        state = wrapper.unwrapped.state()
        assert abs(wrap_angle_radians(state.pole_angle_radians)) <= RL_CATCH_ENTER_ANGLE_RADIANS
        assert (
            abs(state.pole_angular_velocity_radians_per_second)
            <= min(
                BALANCE_START_ANGULAR_SPEED_RADIANS_PER_SECOND,
                RL_CATCH_ENTER_ANGULAR_SPEED_RADIANS_PER_SECOND,
            )
        )
        assert abs(state.cart_velocity_meters_per_second) <= BALANCE_START_CART_SPEED_METERS_PER_SECOND
        moving_starts += abs(state.cart_velocity_meters_per_second) > 0.05
    assert moving_starts > 10


def test_reset_velocity_options_set_true_and_measured_velocities():
    env = CartPoleEnv(randomize_physics=True)
    env.reset(
        seed=0,
        options={
            "pole_angle_radians": 0.1,
            "cart_position_meters": 0.0,
            "pole_angular_velocity_radians_per_second": -1.5,
            "cart_velocity_meters_per_second": 0.3,
        },
    )
    for state in (env.state(), env.measured_state()):
        assert math.isclose(state.pole_angular_velocity_radians_per_second, -1.5)
        assert math.isclose(state.cart_velocity_meters_per_second, 0.3)


def test_balance_wrapper_charges_the_penalty_only_when_the_episode_ends_early():
    from rl.wrappers import BALANCE_TERMINATION_PENALTY, BalanceWrapper

    wrapper = BalanceWrapper(CartPoleEnv())
    wrapper.reset(seed=0, options={"pole_angle_radians": 0.4, "cart_position_meters": 0.0})
    for _ in range(400):
        _, reward, terminated, truncated, _ = wrapper.step(np.array([0.0]))
        if terminated:
            break
        assert reward > -BALANCE_TERMINATION_PENALTY / 2
    assert terminated and reward < -BALANCE_TERMINATION_PENALTY + 2.0

    wrapper.reset(seed=0, options={"pole_angle_radians": 0.0, "cart_position_meters": 0.0})
    wrapper.unwrapped._elapsed_control_steps = wrapper.unwrapped._max_control_steps - 1
    _, reward, terminated, truncated, _ = wrapper.step(np.array([0.0]))
    assert truncated and not terminated and reward > -1.0


def test_balance_wrapper_smooths_commands():
    from rl.wrappers import ACTION_SMOOTHING_PREVIOUS_WEIGHT, BalanceWrapper

    wrapper = BalanceWrapper(CartPoleEnv(sensor_model=False))
    wrapper.reset(seed=0, options={"pole_angle_radians": 0.0, "cart_position_meters": 0.0})
    wrapper.step(np.array([1.0]))
    expected_command = 1.0 - ACTION_SMOOTHING_PREVIOUS_WEIGHT
    assert abs(wrapper.unwrapped._previous_action - expected_command) < 1e-6
