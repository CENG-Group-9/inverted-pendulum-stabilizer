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


def test_balance_wrapper_smooths_commands():
    from rl.wrappers import ACTION_SMOOTHING_PREVIOUS_WEIGHT, BalanceWrapper

    wrapper = BalanceWrapper(CartPoleEnv(sensor_model=False))
    wrapper.reset(seed=0, options={"pole_angle_radians": 0.0, "cart_position_meters": 0.0})
    wrapper.step(np.array([1.0]))
    expected_command = 1.0 - ACTION_SMOOTHING_PREVIOUS_WEIGHT
    assert abs(wrapper.unwrapped._previous_action - expected_command) < 1e-6
