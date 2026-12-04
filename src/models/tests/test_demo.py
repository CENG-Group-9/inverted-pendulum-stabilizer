"""Headless tests of the presentation demo logic (no viewer)."""

from __future__ import annotations

import math

import numpy as np
import pytest

from demo import (
    MODE_LQR,
    MODE_RL,
    MODE_STOP,
    BALANCE_POLICY_PATH,
    SWING_UP_POLICY_PATH,
    DemoSession,
    LqrController,
    StopController,
)
from lqr.evaluate import EpisodeResult
from simulation import params
from simulation.env import CartPoleEnv, wrap_angle_radians

SWING_UP_SECONDS = 15.0


def _angle_degrees(env: CartPoleEnv) -> float:
    return abs(math.degrees(wrap_angle_radians(env.state().pole_angle_radians)))


def test_lqr_mode_swings_up_and_holds_on_nominal_physics():
    env = CartPoleEnv()
    session = DemoSession(env, {MODE_STOP: StopController(), MODE_LQR: LqrController()}, seed=0)
    session.set_mode(MODE_LQR)
    max_cart_position = 0.0
    reason = None
    for _ in range(round(SWING_UP_SECONDS * params.CONTROL_FREQUENCY_HERTZ)):
        report = session.step()
        reason = report.termination_reason
        max_cart_position = max(max_cart_position, abs(env.state().cart_position_meters))
        assert not report.terminated
    # The success rule of lqr/evaluate.py, with the time limit as the demo's end.
    result = EpisodeResult(
        episode_return=0.0,
        length=session.steps,
        upright_fraction=0.0,
        swing_up_time_seconds=None,
        max_cart_position_meters=max_cart_position,
        final_angle_radians=wrap_angle_radians(env.state().pole_angle_radians),
        termination_reason="time_limit",
    )
    assert result.is_success
    assert session.controller.phase == "balancing"


def test_rl_controller_matches_rl_catch_wrapper_step_by_step():
    pytest.importorskip("torch")
    pytest.importorskip("stable_baselines3")
    from stable_baselines3 import PPO

    from demo import RlController
    from rl.policy_io import load_policy_weights
    from rl.wrappers import BalanceWrapper, RlCatchWrapper

    controller = RlController()
    demo_env = CartPoleEnv()
    demo_env.reset(seed=4)
    controller.reset()

    wrapper = RlCatchWrapper(CartPoleEnv(), str(BALANCE_POLICY_PATH))
    swing_up_policy = load_policy_weights(
        PPO("MlpPolicy", BalanceWrapper(CartPoleEnv()), device="cpu"), SWING_UP_POLICY_PATH
    )
    observation, _ = wrapper.reset(seed=4)
    engaged_steps = 0
    for _ in range(1500):
        action, _ = swing_up_policy.predict(observation, deterministic=True)
        command = controller.command(demo_env)
        observation, _, terminated, truncated, info = wrapper.step(action)
        demo_env.step([command])
        assert controller.engaged == info["balance_policy_engaged"]
        np.testing.assert_allclose(
            demo_env.measured_state().pole_angle_radians,
            wrapper.unwrapped.measured_state().pole_angle_radians,
        )
        np.testing.assert_allclose(demo_env._observation(), observation)
        engaged_steps += controller.engaged
        if terminated or truncated:
            break
    assert engaged_steps > 0


def test_stop_commands_zero_and_mode_switch_resets_the_controller():
    class Recording:
        phase = "x"

        def __init__(self) -> None:
            self.resets = 0

        def reset(self) -> None:
            self.resets += 1

        def command(self, env) -> float:
            return 0.25

    recording = Recording()
    env = CartPoleEnv()
    session = DemoSession(env, {MODE_STOP: StopController(), MODE_LQR: recording}, seed=0)
    assert session.step().command == 0.0
    assert not session.set_mode(MODE_RL)  # not available here
    assert session.mode == MODE_STOP
    resets_before = recording.resets
    assert session.set_mode(MODE_LQR)
    assert recording.resets == resets_before + 1
    assert session.step().command == 0.25


@pytest.mark.parametrize("direction", [1, -1])
def test_cart_jog_while_balancing_in_lqr_mode_is_recovered(direction):
    env = CartPoleEnv()
    session = DemoSession(env, {MODE_STOP: StopController(), MODE_LQR: LqrController()}, seed=0)
    session.set_mode(MODE_LQR)
    session.reset(upright=True, seed=0)
    for _ in range(2 * params.CONTROL_FREQUENCY_HERTZ):
        session.step()
    assert session.controller.phase == "balancing"
    session.jog(direction)
    worst_degrees = 0.0
    last_two_seconds = []
    total_steps = 8 * params.CONTROL_FREQUENCY_HERTZ
    for index in range(total_steps):
        assert not session.step().terminated
        worst_degrees = max(worst_degrees, _angle_degrees(env))
        if index >= total_steps - 2 * params.CONTROL_FREQUENCY_HERTZ:
            last_two_seconds.append(_angle_degrees(env))
    assert worst_degrees > 1.0  # the jog is actually felt
    assert max(last_two_seconds) < 10.0


def test_track_limit_is_shown_then_resets_hanging_in_the_same_mode():
    env = CartPoleEnv()
    session = DemoSession(env, {MODE_STOP: StopController()}, seed=0)
    session.reset(upright=False)
    env.data.qpos[env.model.joint("cart_slide").qposadr[0]] = (
        params.CART_CENTER_TRAVEL_LIMIT_METERS * 0.99
    )
    env.data.qvel[env.model.joint("cart_slide").dofadr[0]] = 5.0
    ended = False
    for _ in range(100):
        ended = session.step().terminated
        if ended:
            break
    assert ended and session.end_reason == "track_limit"
    for _ in range(params.CONTROL_FREQUENCY_HERTZ + 2):
        session.step()
    assert session.end_reason is None
    assert session.mode == MODE_STOP
    assert _angle_degrees(env) > 170.0


@pytest.mark.parametrize("direction", [1, -1])
def test_cart_jog_in_stop_mode_moves_the_cart(direction):
    env = CartPoleEnv()
    session = DemoSession(env, {MODE_STOP: StopController()}, seed=0)
    start_meters = env.state().cart_position_meters
    session.jog(direction)
    commands = [session.step().command for _ in range(params.CONTROL_FREQUENCY_HERTZ)]
    assert commands[0] == direction * 1.0
    assert commands[-1] == 0.0
    travel_meters = env.state().cart_position_meters - start_meters
    assert direction * travel_meters > 0.05
