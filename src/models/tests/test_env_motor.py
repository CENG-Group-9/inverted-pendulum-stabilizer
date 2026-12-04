import math
from dataclasses import replace

import mujoco
import numpy as np
import pytest
from gymnasium.utils.env_checker import check_env

from simulation import params
from simulation.env import CartPoleEnv, motor_limited_force_newtons

NO_LOAD_SPEED = params.MOTOR_NO_LOAD_CART_SPEED_METERS_PER_SECOND
MAX_FORCE = params.MAX_FORCE_NEWTONS
NO_LATENCY_PHYSICS = replace(params.NOMINAL_PHYSICS, latency_control_periods=0)


def test_cart_mass_is_the_sum_of_its_parts():
    assert params.CART_MASS_KILOGRAMS > 0.0
    assert params.CART_MASS_KILOGRAMS == pytest.approx(
        sum(params.CART_PART_MASSES_KILOGRAMS.values())
    )


def test_pole_assembly_quantities_are_sane():
    test_disk_mass_kilograms = 0.040  # the rig has no disk; the model must still handle one
    with_disk = params.pole_assembly(tip_disk_mass_kilograms=test_disk_mass_kilograms)
    without_disk = params.POLE_ASSEMBLY_WITHOUT_TIP_DISK
    assert params.POLE_LENGTH_METERS == pytest.approx(
        params.POLE_ROD_START_HEIGHT_METERS + params.POLE_ROD_LENGTH_METERS
    )
    assert params.POLE_ASSEMBLY_MASS_KILOGRAMS == pytest.approx(
        params.POLE_ROD_MASS_KILOGRAMS
        + params.POLE_TIP_DISK_MASS_KILOGRAMS
        + params.NOMINAL_PHYSICS.hub_mass_kilograms
    )
    assert 0.0 < params.POLE_CENTER_OF_MASS_FROM_PIVOT_METERS < params.POLE_LENGTH_METERS
    assert 1e-3 < params.POLE_INERTIA_ABOUT_PIVOT_KILOGRAM_SQUARE_METERS < 1e-2
    assert without_disk.mass_kilograms == pytest.approx(
        with_disk.mass_kilograms - test_disk_mass_kilograms
    )
    assert without_disk.inertia_about_pivot_kilogram_square_meters < (
        with_disk.inertia_about_pivot_kilogram_square_meters
    )


def test_pole_inertia_obeys_the_parallel_axis_theorem():
    pole = params.POLE_ASSEMBLY
    assert pole.inertia_about_pivot_kilogram_square_meters == pytest.approx(
        pole.inertia_about_center_of_mass_kilogram_square_meters
        + pole.mass_kilograms * pole.center_of_mass_from_pivot_meters**2
    )


def test_motor_and_drive_constants():
    assert NO_LOAD_SPEED == pytest.approx(0.667, rel=1e-2)
    assert params.MOTOR_STALL_FORCE_NEWTONS == pytest.approx(24.6, rel=1e-2)
    assert MAX_FORCE == params.MOTOR_STALL_FORCE_NEWTONS
    assert params.DRIVE_REFLECTED_MASS_KILOGRAMS == pytest.approx(4.0, rel=0.1)


def test_armature_matches_the_reflected_mass():
    env = CartPoleEnv()
    dof_address = env.model.joint("cart_slide").dofadr[0]
    assert env.model.dof_armature[dof_address] == pytest.approx(
        params.DRIVE_REFLECTED_MASS_KILOGRAMS
    )
    env.reset(seed=0)
    assert env.model.dof_armature[dof_address] == pytest.approx(
        params.DRIVE_REFLECTED_MASS_KILOGRAMS
    )


def test_nominal_env_uses_nominal_values():
    env = CartPoleEnv()
    env.reset(seed=3)
    assert env.active_physics == params.NOMINAL_PHYSICS
    assert env.model.body_mass[env.model.body("cart").id] == pytest.approx(
        params.CART_MASS_KILOGRAMS
    )
    pole_id = env.model.body("pole").id
    assert env.model.body_mass[pole_id] == pytest.approx(
        params.POLE_ASSEMBLY_MASS_KILOGRAMS
    )
    assert env.model.body_ipos[pole_id][2] == pytest.approx(
        params.POLE_CENTER_OF_MASS_FROM_PIVOT_METERS
    )
    assert env.active_friction == params.NOMINAL_FRICTION


def _model_signature(env: CartPoleEnv) -> tuple:
    return (
        env.active_physics,
        tuple(env.model.body_mass),
        tuple(np.ravel(env.model.body_inertia)),
        tuple(env.model.dof_armature),
        tuple(env.model.dof_frictionloss),
        tuple(env.model.dof_damping),
    )


def test_randomization_depends_on_the_seed():
    env = CartPoleEnv(randomize_physics=True)
    env.reset(seed=1)
    first = _model_signature(env)
    env.reset(seed=2)
    second = _model_signature(env)
    env.reset(seed=1)
    repeated = _model_signature(env)
    assert first != second
    assert first == repeated


def test_randomized_values_stay_inside_their_ranges():
    env = CartPoleEnv(randomize_physics=True)
    for seed in range(50):
        env.reset(seed=seed)
        physics = env.active_physics
        assert 0.8 <= physics.cart_mass_kilograms / params.CART_MASS_KILOGRAMS <= 1.4
        assert 1.0 <= physics.drive_reflected_mass_kilograms <= 7.0
        assert physics.latency_control_periods in (0, 1, 2)
        assert 0.0 <= physics.dead_zone_duty <= 0.08
        assert 0.0 <= physics.tip_disk_mass_kilograms <= 0.040
        assert abs(physics.rod_length_meters - params.POLE_ROD_LENGTH_METERS) <= 0.005 + 1e-12
        assert abs(physics.encoder_zero_offset_radians) <= math.radians(0.3)


def test_old_friction_randomization_still_works():
    env = CartPoleEnv(randomize_friction=True)
    env.reset(seed=1)
    first = env.active_friction
    env.reset(seed=2)
    assert env.active_friction != first
    assert replace(env.active_physics, friction=params.NOMINAL_FRICTION) == (
        params.NOMINAL_PHYSICS
    )


def test_pole_angle_is_a_multiple_of_the_encoder_resolution():
    env = CartPoleEnv()
    env.reset(seed=0)
    resolution = params.SENSOR_POLE_ANGLE_RESOLUTION_RADIANS
    for _ in range(40):
        _, _, _, _, info = env.step(0.3)
        counts = info["measured_state"].pole_angle_radians / resolution
        assert counts == pytest.approx(round(counts), abs=1e-6)
        assert abs(
            info["measured_state"].pole_angle_radians
            - info["state"].pole_angle_radians
        ) <= resolution


def test_encoder_offset_appears_only_when_randomized():
    nominal = CartPoleEnv()
    nominal.reset(seed=0, options={"pole_angle_radians": 0.0})
    assert nominal.measured_state().pole_angle_radians == 0.0
    randomized = CartPoleEnv(randomize_physics=True)
    randomized.reset(seed=0, options={"pole_angle_radians": 0.0})
    offset = randomized.active_physics.encoder_zero_offset_radians
    assert abs(randomized.measured_state().pole_angle_radians - offset) <= (
        params.SENSOR_POLE_ANGLE_RESOLUTION_RADIANS
    )


def test_measured_velocity_is_close_to_true_velocity_at_steady_motion():
    env = CartPoleEnv(physics=NO_LATENCY_PHYSICS)
    env.reset(seed=0, options={"pole_angle_radians": 0.0, "cart_position_meters": -0.3})
    info = {}
    for _ in range(60):
        _, _, _, _, info = env.step(0.4)
    true_velocity = info["state"].cart_velocity_meters_per_second
    measured_velocity = info["measured_state"].cart_velocity_meters_per_second
    assert true_velocity > 0.1
    assert measured_velocity != true_velocity
    assert measured_velocity == pytest.approx(true_velocity, abs=0.05)


def test_sensor_model_off_observes_the_true_state():
    env = CartPoleEnv(sensor_model=False)
    env.reset(seed=0)
    observation, _, _, _, info = env.step(0.2)
    assert observation[4] == pytest.approx(
        info["state"].pole_angular_velocity_radians_per_second
    )
    assert observation[1] == pytest.approx(math.cos(info["state"].pole_angle_radians))


def test_observation_holds_the_previous_action():
    env = CartPoleEnv()
    observation, _ = env.reset(seed=0)
    assert observation.shape == (6,)
    assert observation[5] == 0.0
    observation, _, _, _, _ = env.step(-0.5)
    assert observation[5] == pytest.approx(-0.5)


def test_latency_delays_the_action_by_one_control_period():
    delayed = CartPoleEnv(
        physics=replace(params.NOMINAL_PHYSICS, latency_control_periods=1)
    )
    immediate = CartPoleEnv(physics=NO_LATENCY_PHYSICS)
    delayed.reset(seed=0)
    immediate.reset(seed=0)
    _, _, _, _, first_delayed = delayed.step(0.5)
    _, _, _, _, first_immediate = immediate.step(0.5)
    assert first_delayed["applied_force_newtons"] == 0.0
    assert first_immediate["applied_force_newtons"] > 0.0
    _, _, _, _, second_delayed = delayed.step(0.0)
    assert second_delayed["applied_force_newtons"] == pytest.approx(
        0.5 * MAX_FORCE, rel=0.05
    )


def test_dead_zone_blocks_small_commands():
    env = CartPoleEnv(physics=replace(NO_LATENCY_PHYSICS, dead_zone_duty=0.05))
    env.reset(seed=0)
    _, _, _, _, small = env.step(0.04)
    _, _, _, _, large = env.step(0.06)
    assert small["applied_force_newtons"] == 0.0
    assert large["applied_force_newtons"] > 0.0


def test_full_force_passes_at_rest():
    assert motor_limited_force_newtons(MAX_FORCE, 0.0) == pytest.approx(MAX_FORCE)
    assert motor_limited_force_newtons(-MAX_FORCE, 0.0) == pytest.approx(-MAX_FORCE)


def test_forward_command_vanishes_at_no_load_speed():
    assert motor_limited_force_newtons(MAX_FORCE, NO_LOAD_SPEED) <= 0.0
    assert motor_limited_force_newtons(MAX_FORCE, 2 * NO_LOAD_SPEED) <= 0.0


def test_braking_is_allowed_up_to_the_stall_force():
    assert motor_limited_force_newtons(-MAX_FORCE, NO_LOAD_SPEED) == pytest.approx(
        -MAX_FORCE
    )
    assert motor_limited_force_newtons(MAX_FORCE, -NO_LOAD_SPEED) == pytest.approx(
        MAX_FORCE
    )


def test_weaker_motor_limits_the_force_at_rest():
    limited = motor_limited_force_newtons(MAX_FORCE, 0.0, 0.5 * MAX_FORCE)
    assert limited == pytest.approx(0.5 * MAX_FORCE)


def _peak_speed_holding_full_action(motor_speed_limit: bool) -> float:
    env = CartPoleEnv(motor_speed_limit=motor_speed_limit)
    env.reset(seed=0, options={"cart_position_meters": -0.3, "pole_angle_radians": 0.0})
    env.data.qpos[env.model.joint("cart_slide").qposadr[0]] = -0.3
    mujoco.mj_forward(env.model, env.data)
    peak_speed = 0.0
    for _ in range(round(3.0 * params.CONTROL_FREQUENCY_HERTZ)):
        _, _, terminated, _, info = env.step(1.0)
        peak_speed = max(peak_speed, info["state"].cart_velocity_meters_per_second)
        if terminated:
            break
    return peak_speed


def test_limit_caps_cart_speed():
    assert _peak_speed_holding_full_action(True) <= NO_LOAD_SPEED * 1.05


def test_without_limit_cart_exceeds_no_load_speed():
    assert _peak_speed_holding_full_action(False) > NO_LOAD_SPEED


def test_info_reports_requested_force_when_limit_is_off():
    env = CartPoleEnv(motor_speed_limit=False, physics=NO_LATENCY_PHYSICS)
    env.reset(seed=0)
    _, _, _, _, info = env.step(0.5)
    assert info["applied_force_newtons"] == pytest.approx(0.5 * MAX_FORCE)
    assert "measured_state" in info


def test_gymnasium_environment_checker_passes():
    check_env(CartPoleEnv(), skip_render_check=True)
    check_env(CartPoleEnv(randomize_physics=True), skip_render_check=True)
