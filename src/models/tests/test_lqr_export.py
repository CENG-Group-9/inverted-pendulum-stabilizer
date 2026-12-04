"""Tests for the LQR C header export."""

from __future__ import annotations

import dataclasses
import math
import re

import numpy as np
import pytest

from lqr.export_header import (
    DEFAULT_OUTPUT_PATH,
    c_float_literal,
    c_literal,
    constant_name,
    header_constants,
    render_header,
    state_order_text,
)
from lqr.lqr import LqrConfig, LqrSwingUpController, physical_gain_table
from simulation import params
from simulation.env import CartPoleState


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


DEFINE_PATTERN = re.compile(r"^#define (LQR_\w+) \(([^)]+)\)$", re.MULTILINE)
C_FLOAT_PATTERN = re.compile(r"^-?\d+(\.\d*)?(e[+-]?\d+)?f$")
LQR_PHASE_STATES = (
    _state(0.05, 0.1, 0.1, -0.5),
    _state(0.04, 0.03, 0.08, -0.3),
    _state(0.0, -0.1, -0.05, 0.4),
    _state(-0.02, 0.0, 0.002, 0.0),
    _state(0.1, -0.05, -0.1, 0.5),
)
TOLERANCE_NEWTONS = 1e-3


def _parse_header_constants(header: str) -> dict[str, float]:
    """Read every ``#define LQR_NAME (value)`` of the header as a number."""
    values: dict[str, float] = {}
    for name, text in DEFINE_PATTERN.findall(header):
        values[name] = float(text[:-1] if text.endswith("f") else text)
    return values


def _clamp(value: float, limit: float) -> float:
    """Limit a value to ``[-limit, limit]``."""
    return max(-limit, min(limit, value))


def test_header_has_every_gain_with_its_value() -> None:
    values = _parse_header_constants(render_header())
    for name, value in physical_gain_table(LqrConfig()).items():
        assert abs(values[constant_name(name)] - value) <= 1e-6 * max(1.0, abs(value)), name


def test_header_is_guarded_and_names_are_unique() -> None:
    header = render_header()
    assert header.count("#ifndef BALERION_LQR_GAINS_H") == 1
    assert header.rstrip().endswith("#endif /* BALERION_LQR_GAINS_H */")
    names = re.findall(r"^#define (LQR_\w+) ", header, re.MULTILINE)
    assert len(names) == len(set(names)) == len(header_constants())


def test_committed_header_is_up_to_date() -> None:
    """Regenerate with ``python -m lqr.export_header`` when this fails."""
    assert DEFAULT_OUTPUT_PATH.read_text(encoding="utf-8") == render_header()


def test_every_config_field_and_the_manifold_rate_are_exported() -> None:
    names = header_constants()
    for field in dataclasses.fields(LqrConfig):
        assert field.name in names, field.name
    assert "catch_manifold_rate_per_second" in names
    assert math.isclose(names["catch_manifold_rate_per_second"], 5.42462506, rel_tol=1e-6)


def test_integer_settings_are_exported_as_integers() -> None:
    header = render_header()
    assert "#define LQR_LATENCY_CONTROL_PERIODS (2)" in header
    constants = header_constants(LqrConfig(latency_control_periods=3))
    assert constants["latency_control_periods"] == 3
    assert isinstance(constants["latency_control_periods"], int)
    assert isinstance(constants["pole_angle_cost"], float)


def test_state_order_follows_the_latency() -> None:
    assert state_order_text(0) == "[x_error, x_dot, theta, theta_dot, position_integral]"
    long_text = " ".join(state_order_text(3).split())
    assert long_text.endswith("previous_force_2, previous_force_3]")
    assert "LQR_PREVIOUS_FORCE_3_NEWTONS_PER_NEWTON" in render_header(
        LqrConfig(latency_control_periods=3)
    )


@pytest.mark.parametrize(
    ("value", "expected"),
    [
        (2.0, "2.0f"),
        (0.0, "0.0f"),
        (-0.0, "-0.0f"),
        (-3.0, "-3.0f"),
        (0.5, "0.5f"),
        (-0.25, "-0.25f"),
        (1234567.0, "1234567.0f"),
        (1e-5, "1e-05f"),
        (-2.5e-7, "-2.5e-07f"),
        (1e10, "1e+10f"),
    ],
)
def test_c_float_literal_edge_cases(value: float, expected: str) -> None:
    literal = c_float_literal(value)
    assert literal == expected
    assert C_FLOAT_PATTERN.match(literal)
    assert math.isclose(float(literal[:-1]), value, rel_tol=1e-8, abs_tol=0.0)


@pytest.mark.parametrize("value", [math.inf, -math.inf, math.nan])
def test_c_float_literal_rejects_non_finite_values(value: float) -> None:
    with pytest.raises(ValueError):
        c_float_literal(value)


def test_c_literal_keeps_integers_integral() -> None:
    assert c_literal(2) == "2"
    assert c_literal(-1) == "-1"
    assert c_literal(2.0) == "2.0f"


def test_header_alone_reproduces_the_lqr_phase_force() -> None:
    """Replay steps 3a to 6 of the header comment from its constants, against the controller."""
    constants = _parse_header_constants(render_header())
    latency = int(constants["LQR_LATENCY_CONTROL_PERIODS"])
    gain_names = [
        "LQR_CART_POSITION_NEWTONS_PER_METER",
        "LQR_CART_VELOCITY_NEWTONS_PER_METER_PER_SECOND",
        "LQR_POLE_ANGLE_NEWTONS_PER_RADIAN",
        "LQR_POLE_ANGULAR_VELOCITY_NEWTONS_PER_RADIAN_PER_SECOND",
        "LQR_CART_POSITION_INTEGRAL_NEWTONS_PER_METER_SECOND",
        *[f"LQR_PREVIOUS_FORCE_{index + 1}_NEWTONS_PER_NEWTON" for index in range(latency)],
    ]
    gains = np.array([constants[name] for name in gain_names])
    max_force = constants["LQR_MAX_FORCE_NEWTONS"]
    sample_rate = constants["LQR_CONTROL_FREQUENCY_HERTZ"]
    integral_limit = constants["LQR_CART_POSITION_INTEGRAL_LIMIT_METER_SECONDS"]
    ramp_force = constants["LQR_FRICTION_COMPENSATION_FORCE_RAMP_NEWTONS"]
    speed_threshold = constants["LQR_FRICTION_COMPENSATION_SPEED_METERS_PER_SECOND"]
    integral = 0.0
    previous_forces = [0.0] * latency
    controller = LqrSwingUpController()
    for state in LQR_PHASE_STATES:
        error = state.cart_position_meters
        features = np.array(
            [
                error,
                state.cart_velocity_meters_per_second,
                state.pole_angle_radians,
                state.pole_angular_velocity_radians_per_second,
                integral,
                *previous_forces,
            ]
        )
        design_force = _clamp(float(-gains @ features), max_force)
        integral = _clamp(integral + error / sample_rate, integral_limit)
        previous_forces = [design_force, *previous_forces[: latency - 1]]
        speed = state.cart_velocity_meters_per_second
        ramp = math.copysign(1.0, speed) if abs(speed) >= speed_threshold else _clamp(
            design_force / ramp_force, 1.0
        )
        friction = (
            constants["LQR_CART_DRY_FRICTION_NEWTONS"] * ramp
            + constants["LQR_CART_VISCOUS_FRICTION_NEWTON_SECONDS_PER_METER"] * speed
        )
        expected = _clamp(
            design_force + constants["LQR_FRICTION_COMPENSATION_FRACTION"] * friction, max_force
        )
        assert controller.force_newtons(state) == pytest.approx(expected, abs=TOLERANCE_NEWTONS)
    assert controller.is_lqr_active
    assert max_force == pytest.approx(params.MAX_FORCE_NEWTONS, rel=1e-6)
