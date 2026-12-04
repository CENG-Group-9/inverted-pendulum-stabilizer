"""Tests for the discrete-time LQR and energy-based swing-up controller."""

from __future__ import annotations

import math
from dataclasses import replace

import numpy as np
import pytest

from lqr.lqr import (
    LqrConfig,
    LqrSwingUpController,
    compute_discrete_system,
    compute_latency_system,
    compute_linearized_system,
    compute_lqr_gains,
    physical_gain_table,
    pole_moment_of_inertia_about_center,
)
from simulation import params
from simulation.env import CartPoleEnv, CartPoleState, wrap_angle_radians


def _state(
    cart_position_meters: float,
    cart_velocity_meters_per_second: float,
    pole_angle_radians: float,
    pole_angular_velocity_radians_per_second: float,
) -> CartPoleState:
    """A measured state, with arguments in the order of the control law state vector."""
    return CartPoleState(
        cart_position_meters=cart_position_meters,
        pole_angle_radians=pole_angle_radians,
        cart_velocity_meters_per_second=cart_velocity_meters_per_second,
        pole_angular_velocity_radians_per_second=pole_angular_velocity_radians_per_second,
    )


NOMINAL_TILT_RADIANS = math.radians(5.0)
RANDOMIZED_RIG_SEED = 1
NO_FRICTION_FEED_FORWARD = LqrConfig(friction_compensation_fraction=0.0)
NO_FRICTION_NO_DEAD_ZONE = replace(NO_FRICTION_FEED_FORWARD, dead_zone_compensation_duty=0.0)
# Inside the catch region: slow cart, pole on the stable manifold, small angle.
CATCHABLE_STATE = _state(0.0, 0.0, 0.0005, 0.0)
HANGING_STATE = _state(0.0, 0.0, math.pi, 0.0)


def _run_episode(
    environment: CartPoleEnv,
    controller: LqrSwingUpController,
    seed: int,
    options: dict[str, float] | None,
    target_cart_position_meters: float = 0.0,
) -> tuple[str | None, int, CartPoleState]:
    """Run one full episode on the measured state; return reason, upright steps, end."""
    environment.reset(seed=seed, options=options)
    controller.reset()
    upright_steps = 0
    done = False
    info: dict = {}
    while not done:
        force_command = controller.force_command(
            environment.measured_state(), target_cart_position_meters
        )
        _, _, terminated, truncated, info = environment.step([force_command])
        upright_steps += int(info["is_upright"])
        done = terminated or truncated
    return info["termination_reason"], upright_steps, environment.state()


def test_lqr_closed_loop_is_stable() -> None:
    """Closed-loop discrete-time poles must lie strictly inside the unit circle."""
    config = LqrConfig()
    gains = compute_lqr_gains(config=config)
    assert gains.shape == (5 + config.latency_control_periods,)
    assert np.all(np.isfinite(gains))

    state_matrix, input_matrix = compute_latency_system(config)
    closed_loop_matrix = state_matrix - input_matrix @ gains.reshape(1, -1)
    assert np.all(np.abs(np.linalg.eigvals(closed_loop_matrix)) < 1.0)


def test_open_loop_model_has_one_unstable_pole() -> None:
    """The upright pole is an inverted pendulum: exactly one growing mode."""
    state_matrix, input_matrix = compute_linearized_system()
    assert input_matrix.shape == (4, 1)
    growth_rates = np.linalg.eigvals(state_matrix).real
    assert np.count_nonzero(growth_rates > 1e-6) == 1


def test_linear_model_matches_mujoco_for_one_control_period() -> None:
    """The analytic model must predict MuJoCo's response to a force from rest."""
    frictionless = replace(
        params.NOMINAL_PHYSICS,
        friction=params.FrictionParameters(0.0, 0.0, 0.0, 0.0),
        latency_control_periods=0,
    )
    environment = CartPoleEnv(motor_speed_limit=False, physics=frictionless)
    config = LqrConfig(latency_control_periods=0)
    _, input_matrix = compute_discrete_system(config, frictionless)
    force_command = 0.2
    environment.reset(seed=0, options={"pole_angle_radians": 0.0, "cart_position_meters": 0.0})
    environment.step([force_command])
    state = environment.state()
    force_newtons = force_command * params.MAX_FORCE_NEWTONS
    assert math.isclose(
        state.cart_velocity_meters_per_second, input_matrix[1, 0] * force_newtons, rel_tol=0.02
    )
    assert math.isclose(
        state.pole_angular_velocity_radians_per_second,
        input_matrix[3, 0] * force_newtons,
        rel_tol=0.02,
    )


def test_physical_gain_table_matches_gains() -> None:
    """Exported gains are the controller gains, in newtons per physical unit."""
    config = LqrConfig()
    gains = compute_lqr_gains(config)
    table = physical_gain_table(config)
    assert table["cart_position_newtons_per_meter"] == gains[0]
    assert table["pole_angle_newtons_per_radian"] == gains[2]
    assert table["max_force_newtons"] == params.MAX_FORCE_NEWTONS
    # A push to the right when the pole leans right: positive force, negative gain.
    controller = LqrSwingUpController(config)
    leaning = CartPoleState(0.0, 0.05, 0.0, 0.0)
    assert controller.force_newtons(leaning) > 0.0


def test_force_command_stays_in_range_and_reset_clears_state() -> None:
    """The command is normalized and reset forgets the commands in flight."""
    controller = LqrSwingUpController()
    state = CartPoleState(0.3, math.radians(20.0), 0.5, 3.0)
    command = controller.force_command(state)
    assert -1.0 <= command <= 1.0
    controller.reset()
    assert not controller.is_lqr_active
    fresh_controller = LqrSwingUpController()
    assert controller.force_newtons(state) == fresh_controller.force_newtons(state)


def test_lqr_stabilizes_from_upright_perturbation() -> None:
    """Controller must hold a 5-degree tilt, from either side, on the sensor model."""
    environment = CartPoleEnv(terminate_on_pole_angle_radians=math.radians(30.0))
    controller = LqrSwingUpController()
    for seed, tilt_radians in enumerate((NOMINAL_TILT_RADIANS, -NOMINAL_TILT_RADIANS)):
        reason, _, final_state = _run_episode(
            environment,
            controller,
            seed,
            {"pole_angle_radians": tilt_radians, "cart_position_meters": 0.0},
        )
        assert reason == "time_limit"
        assert controller.is_lqr_active
        assert abs(wrap_angle_radians(final_state.pole_angle_radians)) < math.radians(3.0)
        assert abs(final_state.cart_position_meters) < params.CART_CENTER_TRAVEL_LIMIT_METERS


def test_swing_up_and_stabilize_nominal() -> None:
    """Controller must swing up from hanging down, stay on the track and balance."""
    environment = CartPoleEnv()
    controller = LqrSwingUpController()
    for seed in range(3):
        reason, upright_steps, final_state = _run_episode(environment, controller, seed, None)
        assert reason == "time_limit", f"seed={seed} ended with {reason}"
        assert upright_steps > 0
        assert abs(wrap_angle_radians(final_state.pole_angle_radians)) < math.radians(3.0)


def test_lqr_tracks_target_cart_position() -> None:
    """Controller must move the cart to a non-zero target while staying upright."""
    environment = CartPoleEnv()
    controller = LqrSwingUpController()
    target_position_meters = 0.1
    assert abs(target_position_meters) < params.CART_CENTER_TRAVEL_LIMIT_METERS

    reason, _, final_state = _run_episode(
        environment,
        controller,
        0,
        {"pole_angle_radians": 0.0, "cart_position_meters": 0.0},
        target_cart_position_meters=target_position_meters,
    )
    assert reason == "time_limit"
    assert abs(final_state.cart_position_meters - target_position_meters) < 0.05
    assert abs(wrap_angle_radians(final_state.pole_angle_radians)) < math.radians(3.0)


def _design_force_newtons(state: CartPoleState) -> float:
    """Force of a fresh controller without friction feed-forward or dead-zone lift."""
    return LqrSwingUpController(NO_FRICTION_NO_DEAD_ZONE).force_newtons(state)


def _is_active_after(
    controller: LqrSwingUpController, state: CartPoleState, target_meters: float = 0.0
) -> bool:
    """Feed one state and report whether the controller is in the LQR phase."""
    controller.force_newtons(state, target_meters)
    return controller.is_lqr_active


def test_friction_argument_matches_physics_with_that_friction() -> None:
    """Burak's ``friction=`` keyword is the nominal rig with that friction."""
    friction = params.FrictionParameters(4.0, 3.0, 0.01, 0.0)
    rig = replace(params.NOMINAL_PHYSICS, friction=friction)
    config = LqrConfig()
    gains_with_friction = compute_lqr_gains(config, friction=friction)
    assert np.array_equal(gains_with_friction, compute_lqr_gains(config, physics=rig))
    assert not np.array_equal(gains_with_friction, compute_lqr_gains(config))
    state_matrix, _ = compute_linearized_system(friction=friction)
    assert np.array_equal(state_matrix, compute_linearized_system(rig)[0])
    controller = LqrSwingUpController(config, friction=friction)
    assert np.array_equal(controller.gains, gains_with_friction)


def test_pole_inertia_about_center_is_the_assembly_value() -> None:
    """Parallel axis theorem links it to the inertia about the pivot."""
    assembly = params.POLE_ASSEMBLY
    inertia_about_center = pole_moment_of_inertia_about_center()
    assert inertia_about_center == assembly.inertia_about_center_of_mass_kilogram_square_meters
    inertia_about_pivot = (
        inertia_about_center
        + assembly.mass_kilograms * assembly.center_of_mass_from_pivot_meters**2
    )
    assert math.isclose(
        inertia_about_pivot, assembly.inertia_about_pivot_kilogram_square_meters, rel_tol=1e-9
    )


def test_friction_feed_forward_follows_speed_and_requested_push() -> None:
    """Moving: dry friction along the speed plus viscous; standstill: dry along the push."""
    friction = params.NOMINAL_PHYSICS.friction
    config = LqrConfig()
    fraction = config.friction_compensation_fraction
    for speed in (0.2, -0.2):
        state = _state(0.0, speed, 0.002, 0.0)
        with_feed_forward = LqrSwingUpController(config).force_newtons(state)
        expected = fraction * (
            math.copysign(friction.cart_dry_newtons, speed)
            + friction.cart_viscous_newton_seconds_per_meter * speed
        )
        assert with_feed_forward - _design_force_newtons(state) == pytest.approx(expected)
    still_design = _design_force_newtons(CATCHABLE_STATE)
    assert 0.0 < abs(still_design) < config.friction_compensation_force_ramp_newtons
    still = LqrSwingUpController(config).force_newtons(CATCHABLE_STATE)
    ramp = still_design / config.friction_compensation_force_ramp_newtons
    assert still - still_design == pytest.approx(fraction * friction.cart_dry_newtons * ramp)


def test_friction_feed_forward_is_limited_to_the_motor_force() -> None:
    """Design force plus feed-forward never asks for more than the motor can give."""
    state = _state(0.0, 0.3, 0.5, -2.8)
    assert _design_force_newtons(state) == pytest.approx(params.MAX_FORCE_NEWTONS)
    assert LqrSwingUpController().force_newtons(state) == pytest.approx(params.MAX_FORCE_NEWTONS)


def test_dead_zone_lift_moves_small_commands_past_the_driver_dead_zone() -> None:
    """Small commands gain up to the dead-zone duty; zero duty turns the lift off."""
    duty = LqrConfig().dead_zone_compensation_duty
    plain = _design_force_newtons(CATCHABLE_STATE) / params.MAX_FORCE_NEWTONS
    assert 0.0 < abs(plain) < duty
    lifted = LqrSwingUpController(NO_FRICTION_FEED_FORWARD).force_command(CATCHABLE_STATE)
    assert lifted == pytest.approx(2.0 * plain)
    big = _state(0.0, 0.0, 0.01, 0.0)
    big_plain = _design_force_newtons(big) / params.MAX_FORCE_NEWTONS
    big_lifted = LqrSwingUpController(NO_FRICTION_FEED_FORWARD).force_command(big)
    assert big_lifted == pytest.approx(
        float(np.clip(big_plain + math.copysign(duty, big_plain), -1.0, 1.0))
    )
    unlifted = LqrSwingUpController(NO_FRICTION_NO_DEAD_ZONE).force_command(CATCHABLE_STATE)
    assert unlifted == pytest.approx(plain)


def test_catch_requires_angle_manifold_cart_speed_and_cart_offset() -> None:
    """Each catch condition alone keeps the controller in swing-up when violated."""
    config = LqrConfig()
    on_manifold = _state(0.0, 0.0, 0.1, -0.5)
    assert _is_active_after(LqrSwingUpController(), on_manifold)
    too_tilted = config.switch_to_lqr_angle_radians + 0.01
    state = _state(0.0, 0.0, too_tilted, -3.0)
    assert not _is_active_after(LqrSwingUpController(), state)
    falling_away = _state(0.0, 0.0, 0.1, 3.0)
    assert not _is_active_after(LqrSwingUpController(), falling_away)
    fast = config.catch_max_cart_speed_meters_per_second + 0.05
    assert not _is_active_after(LqrSwingUpController(), _state(0.0, fast, 0.1, -0.5))
    offset = config.catch_max_cart_offset_meters + 0.05
    away = _state(offset, 0.0, 0.1, -0.5)
    assert not _is_active_after(LqrSwingUpController(), away)
    assert _is_active_after(LqrSwingUpController(), away, target_meters=offset)


def test_lqr_releases_beyond_45_degrees_and_keeps_hysteresis_between() -> None:
    """Between the catch angle and the release angle the phase does not flip."""
    controller = LqrSwingUpController()
    assert _is_active_after(controller, _state(0.0, 0.0, 0.1, -0.5))
    assert _is_active_after(controller, _state(0.0, 0.0, 0.7, 0.0))
    release_radians = math.radians(45.0) + 0.01
    assert not _is_active_after(controller, _state(0.0, 0.0, release_radians, 0.0))


def test_position_integral_is_clamped_zeroed_on_catch_and_on_reset() -> None:
    """Anti-windup bound, freeze during swing-up, zero on catch and on reset."""
    config = LqrConfig()
    limit = config.cart_position_integral_limit_meter_seconds
    period_seconds = 1.0 / config.control_frequency_hertz
    controller = LqrSwingUpController(config)
    offset_state = _state(0.25, 0.0, 0.0, 0.0)
    controller.force_newtons(offset_state)
    assert controller._position_integral_meter_seconds == pytest.approx(0.25 * period_seconds)
    for _ in range(1000):
        controller.force_newtons(offset_state)
    assert controller._position_integral_meter_seconds == limit
    for _ in range(2000):
        controller.force_newtons(_state(-0.25, 0.0, 0.0, 0.0))
    assert controller._position_integral_meter_seconds == -limit
    controller.force_newtons(HANGING_STATE)
    assert not controller.is_lqr_active
    assert controller._position_integral_meter_seconds == -limit
    controller.force_newtons(offset_state)
    assert controller._position_integral_meter_seconds == pytest.approx(0.25 * period_seconds)
    controller.reset()
    assert controller._position_integral_meter_seconds == 0.0


def test_previous_forces_are_newest_first_saturated_and_before_friction() -> None:
    """The queue holds saturated design forces, newest at index 0, in both phases."""
    controller = LqrSwingUpController(NO_FRICTION_NO_DEAD_ZONE)
    states = (
        _state(0.05, 0.0, 0.1, -0.5),
        _state(0.04, 0.0, 0.08, -0.3),
        _state(0.0, 0.0, -0.05, 0.4),
    )
    forces = [controller.force_newtons(state) for state in states]
    assert list(controller._previous_forces_newtons) == [forces[2], forces[1]]
    controller.reset()
    assert list(controller._previous_forces_newtons) == [0.0, 0.0]
    moving = _state(0.0, 0.2, 0.02, 0.0)
    with_friction = LqrSwingUpController(LqrConfig())
    returned = with_friction.force_newtons(moving)
    stored_force = with_friction._previous_forces_newtons[0]
    assert stored_force == pytest.approx(_design_force_newtons(moving))
    assert returned != pytest.approx(stored_force)
    swing_up = LqrSwingUpController(NO_FRICTION_NO_DEAD_ZONE)
    swing_up.force_newtons(_state(0.0, 0.0, 2.0, 5.0))
    assert 0.0 < abs(swing_up._previous_forces_newtons[0]) <= params.MAX_FORCE_NEWTONS


def test_zero_latency_design_has_no_force_queue() -> None:
    """With latency 0 the gain row has no previous-force entries and nothing is queued."""
    controller = LqrSwingUpController(LqrConfig(latency_control_periods=0))
    assert controller.gains.shape == (5,)
    assert math.isfinite(controller.force_newtons(_state(0.0, 0.0, 0.1, -0.5)))


def test_lqr_balances_one_randomized_rig() -> None:
    """A short balance run on a rig with random masses, friction, motor and latency."""
    environment = CartPoleEnv(
        randomize_physics=True, terminate_on_pole_angle_radians=math.radians(30.0)
    )
    reason, _, final_state = _run_episode(
        environment,
        LqrSwingUpController(),
        RANDOMIZED_RIG_SEED,
        {"pole_angle_radians": NOMINAL_TILT_RADIANS, "cart_position_meters": 0.0},
    )
    assert reason == "time_limit"
    assert abs(wrap_angle_radians(final_state.pole_angle_radians)) < math.radians(3.0)
