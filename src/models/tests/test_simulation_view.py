"""Tests for the interactive simulation session and control buttons."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

from simulation.env import CartPoleEnv, wrap_angle_radians
from simulation.view import (
    ControlApproach,
    RlPolicyNotFoundError,
    SimulationSession,
    SimulationWindow,
    load_rl_policy,
)


class FakeRlPolicy:
    """Deterministic stub RL policy returning a fixed normalized force."""

    def __init__(self, action_value: float = 0.5) -> None:
        self._action_value = action_value
        self.observations: list[np.ndarray] = []

    def predict(
        self, observation: np.ndarray, deterministic: bool = True
    ) -> tuple[np.ndarray, None]:
        """Record the observation and return the configured action."""
        assert deterministic
        self.observations.append(observation.copy())
        return np.array([self._action_value], dtype=np.float32), None


def _create_session(fake_policy: FakeRlPolicy | None = None) -> SimulationSession:
    policy = FakeRlPolicy() if fake_policy is None else fake_policy
    return SimulationSession(
        environment=CartPoleEnv(),
        rl_policy_loader=lambda: policy,
        seed=0,
    )


def test_simulation_starts_frozen_in_initial_state() -> None:
    """Session must open frozen in the initial state and ignore steps until started."""
    session = _create_session()
    initial_state = session.initial_state

    assert not session.is_running
    assert session.active_approach is None
    assert session.state == initial_state

    assert session.step_once() is None
    assert session.state == initial_state
    assert session.step_count == 0


def test_selecting_lqr_starts_and_stabilizes_from_initial_state() -> None:
    """Selecting LQR must start from the initial state and swing the pole upright."""
    session = _create_session()
    session.select_approach(ControlApproach.LQR)

    assert session.is_running
    assert session.active_approach == ControlApproach.LQR
    assert session.state == session.initial_state

    for _step in range(1500):
        session.step_once()

    final_state = session.state
    assert abs(wrap_angle_radians(final_state.pole_angle_radians)) < math.radians(2.0)


def test_switching_approaches_resets_to_initial_state_before_starting() -> None:
    """Switching between LQR and RL must return the rig to its initial state first."""
    fake_policy = FakeRlPolicy(action_value=0.6)
    session = _create_session(fake_policy=fake_policy)
    initial_state = session.initial_state

    session.select_approach(ControlApproach.LQR)
    for _step in range(250):
        session.step_once()
    assert session.state != initial_state
    assert session.step_count == 250

    session.select_approach(ControlApproach.RL)
    assert session.is_running
    assert session.active_approach == ControlApproach.RL
    assert session.step_count == 0
    assert session.state == initial_state

    session.step_once()
    assert len(fake_policy.observations) == 1
    assert session.step_count == 1
    assert session.state != initial_state

    session.select_approach(ControlApproach.LQR)
    assert session.is_running
    assert session.active_approach == ControlApproach.LQR
    assert session.step_count == 0
    assert session.state == initial_state


def test_stop_freezes_and_brings_system_to_initial_state() -> None:
    """Stopping while active must freeze the rig and restore its initial state."""
    session = _create_session()
    initial_state = session.initial_state

    session.select_approach(ControlApproach.LQR)
    for _step in range(100):
        session.step_once()
    assert session.state != initial_state

    session.stop()
    assert not session.is_running
    assert session.active_approach is None
    assert session.step_count == 0
    assert session.state == initial_state

    assert session.step_once() is None
    assert session.state == initial_state


def test_missing_rl_weights_raises_explicit_error(tmp_path: Path) -> None:
    """Loading missing RL weights must raise RlPolicyNotFoundError."""
    missing_path = tmp_path / "missing_policy.zip"
    with pytest.raises(RlPolicyNotFoundError):
        load_rl_policy(algorithm="ppo", model_path=missing_path)


def test_window_buttons_control_simulation_lifecycle() -> None:
    """SimulationWindow must expose LQR, RL, and STOP buttons wired to the session."""
    fake_policy = FakeRlPolicy(action_value=0.4)
    session = _create_session(fake_policy=fake_policy)
    window = SimulationWindow(session=session, rl_algorithm="ppo")

    try:
        assert window._lqr_button.cget("text") == "LQR"
        assert window._rl_button.cget("text") == "RL"
        assert window._stop_button.cget("text") == "STOP"
        assert not session.is_running

        window._lqr_button.invoke()
        assert session.is_running
        assert session.active_approach == ControlApproach.LQR
        for _step in range(25):
            session.step_once()
        assert session.state != session.initial_state

        window._rl_button.invoke()
        assert session.is_running
        assert session.active_approach == ControlApproach.RL
        assert session.state == session.initial_state
        session.step_once()
        assert session.state != session.initial_state

        window._stop_button.invoke()
        assert not session.is_running
        assert session.active_approach is None
        assert session.state == session.initial_state
    finally:
        window._on_close()
