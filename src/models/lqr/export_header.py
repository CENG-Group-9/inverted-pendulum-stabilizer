"""Write the LQR controller as a C header for the ESP32 firmware.

Run from ``src/models``::

    python -m lqr.export_header
    python -m lqr.export_header --output path/to/lqr_gains.h

Only the default ``LqrConfig`` on the nominal rig is exported; a tuned config is
exported by calling ``render_header(config)`` from code.

The header is complete: with it alone, firmware can reproduce
``lqr.lqr.LqrSwingUpController`` exactly. It holds every constant the controller
uses (feedback gains, swing-up, catch, friction and dead-zone settings, rig
quantities, derived values) and, in a comment block, the algorithm itself. That
block is ``ALGORITHM_COMMENT`` below; keep it in step with ``lqr/lqr.py`` and
``tests/test_lqr_export.py`` will notice a stale ``lqr_gains.h``.

Units and signs follow ``simulation/env.py``: meters, seconds, radians, newtons;
pole angle 0 is upright and pi is hanging; positive force pushes the cart toward
positive position. In short:

- Wrap the angle to [-pi, pi) and clamp the target to the travel limit.
- Run the rail guard first: it brakes the cart at full force when it heads for the rail
  end faster than it can stop.
- Pick a phase: swing-up (cart speed reference from the pole energy) or LQR, with
  hysteresis. LQR is caught when the cart can reach the speed and place it needs.
- LQR law: ``force = -(K . state)`` with state ``[x - target, x_dot, theta,
  theta_dot, position_integral, previous_force_1 ... previous_force_N]``, where
  ``N = latency_control_periods`` and the previous forces are newest first.
- Saturate, store the saturated force in the queue, add the friction
  feed-forward, saturate again, normalize by the maximum force and lift the
  command past the motor dead zone.
"""

from __future__ import annotations

import argparse
import dataclasses
import math
import textwrap
from pathlib import Path

from lqr.lqr import (
    LqrConfig,
    catch_manifold_rate_per_second,
    physical_gain_table,
    pole_effective_length_meters,
    rig_model,
)
from simulation import params

DEFAULT_OUTPUT_PATH = Path(__file__).resolve().parent / "lqr_gains.h"
HEADER_GUARD = "BALERION_LQR_GAINS_H"
STATE_ORDER_PLACEHOLDER = "@STATE_ORDER@"
STATE_ORDER_WRAP_COLUMNS = 76

ALGORITHM_COMMENT = """\
Controller algorithm. It is identical to lqr.lqr.LqrSwingUpController.force_command.

Names below are the macros of this file without the LQR_ prefix. Units are SI: meters,
seconds, radians, newtons. Pole angle 0 is upright and pi is hanging down. Positive force
pushes the cart toward positive position. Fs is CONTROL_FREQUENCY_HERTZ. Run steps 0 to 7
once per control period, in this order (step 3 is 3a or 3b), with the measured cart
position x (m), cart velocity x_dot (m/s), pole angle theta (rad), pole angular velocity
theta_dot (rad/s) and the requested cart target (m, default 0). All maths is plain real
arithmetic; float is enough, but the swing-up energy needs sin() and cos().

Persistent state, reset to the values below at the start of every episode:
  lqr_active = false          position_integral = 0.0 (meter-seconds)
  previous_forces[0..N-1] = 0.0 (newtons), N = LATENCY_CONTROL_PERIODS, index 0 is newest.
  With N = 0 the queue is empty and steps 3a and 5 skip it.

0. Rail guard (first, in every phase).
   stop = x_dot^2 / (2 * RAIL_GUARD_BRAKING_DECELERATION_METERS_PER_SECOND_SQUARED)
          + |x_dot| * RAIL_GUARD_REACTION_TIME_SECONDS
   If x * x_dot > 0 and |x| + stop > RAIL_GUARD_POSITION_METERS (x is the raw position,
   not x_error): set lqr_active = false, design_force = -copysign(MAX_FORCE_NEWTONS, x_dot),
   store design_force in the queue as in step 5, and return design_force / MAX_FORCE_NEWTONS
   as the command. The guard adds no friction feed-forward and no dead-zone lift, and it
   changes neither the position integral nor the later steps.

1. Wrap the angle and clamp the target.
   theta = floored_mod(theta + pi, 2 * pi) - pi, so theta is in [-pi, pi). Floored means
   the result takes the sign of the divisor (Python %), not of the dividend (C fmod).
   target = clamp(target, -CART_TRAVEL_LIMIT_METERS, +CART_TRAVEL_LIMIT_METERS).
   x_error = x - target.

2. Choose the phase (hysteresis).
   If lqr_active: when |theta| > SWITCH_TO_SWING_UP_ANGLE_RADIANS set lqr_active = false.
   The catch test is not made in that step, so swing-up runs for the rest of it.
   If not lqr_active: set lqr_active = true and position_integral = 0.0 when all hold:
     |theta| <= SWITCH_TO_LQR_ANGLE_RADIANS
     |need| < CATCH_SPEED_FRACTION * MOTOR_NO_LOAD_CART_SPEED_METERS_PER_SECOND
     |x_error + need / CATCH_MANIFOLD_RATE_PER_SECOND|
         < CATCH_TRAVEL_FRACTION * CART_TRAVEL_LIMIT_METERS
   with s = theta_dot + CATCH_MANIFOLD_RATE_PER_SECOND * theta and
   need = x_dot + POLE_EFFECTIVE_LENGTH_METERS * s. CATCH_MANIFOLD_RATE_PER_SECOND =
   sqrt(m*l*g / I) is the rate of the upright saddle and POLE_EFFECTIVE_LENGTH_METERS =
   I / (m*l). need is the cart speed that brings the pole onto its stable manifold, and
   need / rate is how far the cart still travels while it does so.
   The integral is zeroed only on catch, never on release.

3a. Raw design force, phase LQR (lqr_active is true).
   state = @STATE_ORDER@
   Previous forces are the stored design forces of step 5, newest first.
   raw_force = -(K . state), with K the gains in the order of the macros named
   CART_POSITION_NEWTONS_PER_METER, CART_VELOCITY_NEWTONS_PER_METER_PER_SECOND,
   POLE_ANGLE_NEWTONS_PER_RADIAN, POLE_ANGULAR_VELOCITY_NEWTONS_PER_RADIAN_PER_SECOND,
   CART_POSITION_INTEGRAL_NEWTONS_PER_METER_SECOND, PREVIOUS_FORCE_1_NEWTONS_PER_NEWTON, ...
   The position_integral in the state is the value from before this step. Right after
   computing raw_force (and only in this phase) update it with this step's x_error:
   position_integral = clamp(position_integral + x_error / Fs,
                             -CART_POSITION_INTEGRAL_LIMIT_METER_SECONDS,
                             +CART_POSITION_INTEGRAL_LIMIT_METER_SECONDS).
   The integral is therefore the sum of (x - target) / Fs, clamped each period, and it is
   frozen during swing-up.

3b. Raw design force, phase swing-up (lqr_active is false).
   Let I = POLE_INERTIA_ABOUT_PIVOT_KILOGRAM_SQUARE_METERS,
       potential_scale = POLE_MASS_MOMENT_KILOGRAM_METERS * GRAVITY_METERS_PER_SECOND_SQUARED.
   normalized_energy = (0.5 * I * theta_dot^2 + potential_scale * (cos(theta) - 1))
                       / potential_scale
   If |theta_dot| < SWING_UP_STILL_ANGULAR_SPEED_RADIANS_PER_SECOND and
      |theta| > SWING_UP_STILL_ANGLE_RADIANS (hanging still), move away from the nearer rail:
       reference_speed = (x > 0 ? -1 : +1) * 0.5 * SWING_UP_SPEED_LIMIT_METERS_PER_SECOND
   else
       reference_speed = clamp(SWING_UP_ENERGY_SPEED_GAIN_METERS_PER_SECOND
                               * (normalized_energy - SWING_UP_ENERGY_TARGET)
                               * (sin(theta) + SWING_UP_ANGULAR_VELOCITY_LEAD_SECONDS
                                               * theta_dot * cos(theta))
                               - SWING_UP_CENTERING_GAIN_PER_SECOND * x_error,
                               -SWING_UP_SPEED_LIMIT_METERS_PER_SECOND,
                               +SWING_UP_SPEED_LIMIT_METERS_PER_SECOND)
   raw_force = TOTAL_TRANSLATING_MASS_KILOGRAMS * SWING_UP_SPEED_TRACKING_GAIN_PER_SECOND
               * (reference_speed - x_dot)
   (that mass is the cart plus reflected drive inertia plus the pole mass.)

4. Saturate the design force.
   design_force = clamp(raw_force, -MAX_FORCE_NEWTONS, +MAX_FORCE_NEWTONS).

5. Update the previous-force queue (both phases, after step 4, before steps 6 and 7).
   What is stored is design_force: newtons, saturated, before friction feed-forward and
   before the dead-zone lift. If N > 0: for k = N-1 down to 1 previous_forces[k] =
   previous_forces[k-1]; then previous_forces[0] = design_force. So the value stored now
   is "previous force 1" in the next period, the oldest value is dropped, and step 3 of
   this period has used the queue as it was before this update.

6. Friction feed-forward (applied only to the output, never stored in the queue).
   speed = x_dot (the measured velocity).
   If |speed| >= FRICTION_COMPENSATION_SPEED_METERS_PER_SECOND then ramp = +1 if speed > 0
   else -1; otherwise
   ramp = clamp(design_force / FRICTION_COMPENSATION_FORCE_RAMP_NEWTONS, -1, +1).
   friction_force = CART_DRY_FRICTION_NEWTONS * ramp
                    + CART_VISCOUS_FRICTION_NEWTON_SECONDS_PER_METER * speed
   force_newtons = clamp(design_force + FRICTION_COMPENSATION_FRACTION * friction_force,
                         -MAX_FORCE_NEWTONS, +MAX_FORCE_NEWTONS).

7. Normalize and lift past the dead zone.
   command = force_newtons / MAX_FORCE_NEWTONS
   If DEAD_ZONE_COMPENSATION_DUTY > 0:
     command = command + DEAD_ZONE_COMPENSATION_DUTY
                         * clamp(command / DEAD_ZONE_COMPENSATION_DUTY, -1, +1)
   command = clamp(command, -1, +1).
   The command is the normalized force for the motor driver: +1 is MAX_FORCE_NEWTONS toward
   positive position, 0 is no force. Small commands are lifted by up to the dead-zone duty.
"""


def constant_name(field_name: str) -> str:
    """C macro name for one constant."""
    return "LQR_" + field_name.upper()


def header_constants(config: LqrConfig = LqrConfig()) -> dict[str, float | int]:
    """All exported constants by name, in physical units; integer settings stay integers."""
    constants: dict[str, float | int] = {}
    constants.update(physical_gain_table(config))
    for field in dataclasses.fields(config):
        value = getattr(config, field.name)
        constants[field.name] = int(value) if field.type == "int" else float(value)
    model = rig_model(params.NOMINAL_PHYSICS)
    constants["translating_mass_kilograms"] = model.translating_mass_kilograms
    constants["total_translating_mass_kilograms"] = model.total_translating_mass_kilograms
    constants["pole_mass_moment_kilogram_meters"] = model.pole_mass_moment_kilogram_meters
    constants["pole_inertia_about_pivot_kilogram_square_meters"] = (
        model.pole_inertia_about_pivot_kilogram_square_meters
    )
    constants["catch_manifold_rate_per_second"] = catch_manifold_rate_per_second(model)
    constants["pole_effective_length_meters"] = pole_effective_length_meters(model)
    constants["motor_no_load_cart_speed_meters_per_second"] = (
        params.MOTOR_NO_LOAD_CART_SPEED_METERS_PER_SECOND
    )
    constants["cart_dry_friction_newtons"] = model.cart_dry_newtons
    constants["cart_viscous_friction_newton_seconds_per_meter"] = (
        model.cart_viscous_newton_seconds_per_meter
    )
    constants["cart_travel_limit_meters"] = params.CART_CENTER_TRAVEL_LIMIT_METERS
    constants["gravity_meters_per_second_squared"] = params.GRAVITY_METERS_PER_SECOND_SQUARED
    return constants


def c_float_literal(value: float) -> str:
    """A C float literal; always has a decimal point or exponent so the f suffix is valid."""
    if not math.isfinite(value):
        raise ValueError(f"cannot export a non-finite value: {value}")
    text = f"{value:.9g}"
    if "." not in text and "e" not in text:
        text += ".0"
    return text + "f"


def c_literal(value: float | int) -> str:
    """A C literal: integers stay integers, everything else is a float."""
    if isinstance(value, int):
        return str(value)
    return c_float_literal(value)


def state_order_text(latency_control_periods: int) -> str:
    """The LQR state vector, with one previous force entry per period of latency."""
    entries = [
        "x_error",
        "x_dot",
        "theta",
        "theta_dot",
        "position_integral",
        *[f"previous_force_{index + 1}" for index in range(latency_control_periods)],
    ]
    text = "[" + ", ".join(entries) + "]"
    return textwrap.fill(
        text, width=STATE_ORDER_WRAP_COLUMNS, subsequent_indent="           "
    )


def render_header(config: LqrConfig = LqrConfig()) -> str:
    """The header text."""
    comment = ALGORITHM_COMMENT.replace(
        STATE_ORDER_PLACEHOLDER, state_order_text(config.latency_control_periods)
    )
    comment_lines = [("  " + line).rstrip() for line in comment.splitlines()]
    lines = [
        "/* Generated by src/models/lqr/export_header.py. Do not edit by hand. */",
        "/*",
        *comment_lines,
        "*/",
        f"#ifndef {HEADER_GUARD}",
        f"#define {HEADER_GUARD}",
        "",
    ]
    for name, value in header_constants(config).items():
        lines.append(f"#define {constant_name(name)} ({c_literal(value)})")
    lines += ["", f"#endif /* {HEADER_GUARD} */", ""]
    return "\n".join(lines)


def main() -> None:
    """Write the header file."""
    parser = argparse.ArgumentParser(
        description=(
            "Export the LQR controller constants and algorithm as a C header. "
            "Only the default LqrConfig on the nominal rig is exported."
        )
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=DEFAULT_OUTPUT_PATH,
        help=f"header path (default: {DEFAULT_OUTPUT_PATH})",
    )
    arguments = parser.parse_args()
    with arguments.output.open("w", encoding="utf-8", newline="\n") as header_file:
        header_file.write(render_header())
    print(f"wrote {arguments.output}")


if __name__ == "__main__":
    main()
