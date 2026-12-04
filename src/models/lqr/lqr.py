"""LQR balance and energy swing-up controller for the cart-pole rig.

Based on Ahmet Burak's lqr-burak controller, adapted to the hardware model
(pole assembly, reflected drive inertia, motor limit, latency, sensor model).

The controller has two phases:
1. Energy-based swing-up: the cart speed is steered toward a reference that
   pumps the pole energy to its target, with weak cart centering.
2. Discrete-time LQR around upright on the state
   ``[cart_position, cart_velocity, pole_angle, pole_angular_velocity]``,
   augmented with the commands still in flight, so that the control latency
   is part of the design.

A rail guard runs before both phases and brakes the cart at full force when it
is heading for the end of the rail faster than it can stop.

The model is the exact linearization of the MuJoCo rig: the cart translates
with its mass plus the reflected drive inertia (the slide armature), and the
pole is the rigid assembly of ``params.pole_assembly``.

Compatibility with Burak's API: ``friction=`` is still accepted as a keyword by
``compute_linearized_system``, ``compute_lqr_gains`` and ``LqrSwingUpController``
(it replaces the friction of ``physics``), and
``pole_moment_of_inertia_about_center()`` is kept. Intentional breaks: the gain
vector has ``5 + latency_control_periods`` entries (the first four are Burak's
plant state gains), and the second positional argument is now ``physics``, not
``friction``.

Run from ``src/models`` so that ``simulation`` can be imported::

    from lqr.lqr import LqrSwingUpController
    from simulation.env import CartPoleEnv

    controller = LqrSwingUpController()
    force_command = controller.force_command(env.measured_state())
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, replace

import numpy as np
from scipy import linalg

from simulation import params
from simulation.env import CartPoleState, wrap_angle_radians


# Position of the cart position integral in the augmented state.
INTEGRAL_INDEX = 4


@dataclass(frozen=True)
class LqrConfig:
    """Tuning parameters for LQR balance and energy-based swing-up."""

    # LQR weights on the state and on the force in newtons.
    cart_position_cost: float = 247.096
    cart_velocity_cost: float = 13.2175
    pole_angle_cost: float = 6000
    pole_angular_velocity_cost: float = 1.1764
    cart_position_integral_cost: float = 5.3037
    force_cost: float = 0.2
    # Anti-windup bound on the cart position integral, in meter-seconds.
    cart_position_integral_limit_meter_seconds: float = 0.2
    # LQR takes over inside the catch angle when the cart can follow the pole.
    switch_to_lqr_angle_radians: float = 0.627
    switch_to_swing_up_angle_radians: float = math.radians(45.0)
    # Catch needs the speed the cart must reach and its landing point inside these
    # fractions of the motor no-load speed and of the cart travel.
    catch_speed_fraction: float = 0.85
    catch_travel_fraction: float = 0.85
    # Swing-up: cart speed reference from the pole energy (normalized by its upright value).
    swing_up_energy_target: float = 0.16
    swing_up_energy_speed_gain_meters_per_second: float = 3.0
    # Lead of the angular velocity in the pump direction sin(angle) + lead * velocity * cos(angle).
    swing_up_angular_velocity_lead_seconds: float = 0.05
    swing_up_centering_gain_per_second: float = 2.5
    swing_up_speed_limit_meters_per_second: float = 0.55
    swing_up_speed_tracking_gain_per_second: float = 15.0
    # Hanging this still (speed, angle) the cart starts moving away from the nearer rail.
    swing_up_still_angular_speed_radians_per_second: float = 0.05
    swing_up_still_angle_radians: float = 2.9
    # Rail guard: brake when position + stopping distance would pass the guard position.
    rail_guard_braking_deceleration_meters_per_second_squared: float = 4.0
    rail_guard_reaction_time_seconds: float = 0.02
    rail_guard_position_meters: float = 0.33
    # Share of the nominal cart friction that is fed forward (above 1: friction is an estimate).
    friction_compensation_fraction: float = 2.0717
    # Speed below which the dry friction compensation follows the requested force.
    friction_compensation_speed_meters_per_second: float = 0.02
    # Requested force that already counts as a full push direction for it.
    friction_compensation_force_ramp_newtons: float = 1.0
    # PWM duty skipped by the motor driver; small commands are lifted past it.
    dead_zone_compensation_duty: float = 0.0125
    control_frequency_hertz: float = float(params.CONTROL_FREQUENCY_HERTZ)
    # Design latency: one period above the nominal one, as margin for 0 to 2.
    latency_control_periods: int = 2

    def __post_init__(self) -> None:
        state_costs = (
            self.cart_position_cost,
            self.cart_velocity_cost,
            self.pole_angle_cost,
            self.pole_angular_velocity_cost,
            self.cart_position_integral_cost,
        )
        if min(state_costs) < 0.0:
            raise ValueError("state costs must not be negative")
        if self.force_cost <= 0.0:
            raise ValueError("force_cost must be positive")
        if self.latency_control_periods < 0:
            raise ValueError("latency_control_periods must not be negative")
        if self.switch_to_lqr_angle_radians >= self.switch_to_swing_up_angle_radians:
            raise ValueError("switch_to_lqr angle must be smaller than switch_to_swing_up angle")
        if self.friction_compensation_force_ramp_newtons <= 0.0:
            raise ValueError("friction_compensation_force_ramp_newtons must be positive")
        if not 0.0 <= self.dead_zone_compensation_duty < 1.0:
            raise ValueError("dead_zone_compensation_duty must be in [0, 1)")


@dataclass(frozen=True)
class RigModel:
    """Planar cart-pole quantities that the controller is designed with."""

    translating_mass_kilograms: float
    pole_mass_kilograms: float
    pole_center_of_mass_meters: float
    pole_inertia_about_pivot_kilogram_square_meters: float
    cart_viscous_newton_seconds_per_meter: float
    cart_dry_newtons: float
    pole_viscous_newton_meter_seconds_per_radian: float

    @property
    def pole_mass_moment_kilogram_meters(self) -> float:
        """Pole mass times the pivot to center of mass distance."""
        return self.pole_mass_kilograms * self.pole_center_of_mass_meters

    @property
    def total_translating_mass_kilograms(self) -> float:
        """Mass the cart force accelerates when the pole is held still."""
        return self.translating_mass_kilograms + self.pole_mass_kilograms


def pole_effective_length_meters(model: RigModel) -> float:
    """Length I / (m*l) of the equivalent simple pendulum (cart acceleration to angle)."""
    return (
        model.pole_inertia_about_pivot_kilogram_square_meters
        / model.pole_mass_moment_kilogram_meters
    )


def catch_manifold_rate_per_second(model: RigModel) -> float:
    """Rate sqrt(m*l*g/I) of the upright saddle; the stable manifold is rate = -it * angle."""
    return math.sqrt(
        model.pole_mass_moment_kilogram_meters
        * params.GRAVITY_METERS_PER_SECOND_SQUARED
        / model.pole_inertia_about_pivot_kilogram_square_meters
    )


def _with_friction(
    physics: params.PhysicsParameters, friction: params.FrictionParameters | None
) -> params.PhysicsParameters:
    """The rig with the given friction, for callers that only know friction."""
    return physics if friction is None else replace(physics, friction=friction)


def pole_moment_of_inertia_about_center() -> float:
    """Moment of inertia of the nominal pole assembly about its center of mass."""
    return params.POLE_ASSEMBLY.inertia_about_center_of_mass_kilogram_square_meters


def rig_model(physics: params.PhysicsParameters = params.NOMINAL_PHYSICS) -> RigModel:
    """Build the design model of one rig configuration."""
    pole = params.pole_assembly(
        rod_length_meters=physics.rod_length_meters,
        hub_mass_kilograms=physics.hub_mass_kilograms,
        tip_disk_mass_kilograms=physics.tip_disk_mass_kilograms,
    )
    friction = physics.friction
    return RigModel(
        translating_mass_kilograms=(
            physics.cart_mass_kilograms + physics.drive_reflected_mass_kilograms
        ),
        pole_mass_kilograms=pole.mass_kilograms,
        pole_center_of_mass_meters=pole.center_of_mass_from_pivot_meters,
        pole_inertia_about_pivot_kilogram_square_meters=(
            pole.inertia_about_pivot_kilogram_square_meters
        ),
        cart_viscous_newton_seconds_per_meter=(
            friction.cart_viscous_newton_seconds_per_meter
        ),
        cart_dry_newtons=friction.cart_dry_newtons,
        pole_viscous_newton_meter_seconds_per_radian=(
            friction.pole_viscous_newton_meter_seconds_per_radian
        ),
    )


def compute_linearized_system(
    physics: params.PhysicsParameters = params.NOMINAL_PHYSICS,
    friction: params.FrictionParameters | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    """Return continuous-time ``(state_matrix, input_matrix)`` around upright.

    State vector is ``[cart_position_meters, cart_velocity_meters_per_second,
    pole_angle_radians, pole_angular_velocity_radians_per_second]``, and input
    is horizontal cart force in newtons. ``friction`` overrides the friction of
    ``physics``.
    """
    model = rig_model(_with_friction(physics, friction))
    total_mass = model.total_translating_mass_kilograms
    inertia = model.pole_inertia_about_pivot_kilogram_square_meters
    mass_moment = model.pole_mass_moment_kilogram_meters
    gravity = params.GRAVITY_METERS_PER_SECOND_SQUARED
    determinant = total_mass * inertia - mass_moment**2
    cart_viscous = model.cart_viscous_newton_seconds_per_meter
    pole_viscous = model.pole_viscous_newton_meter_seconds_per_radian

    state_matrix = np.array(
        [
            [0.0, 1.0, 0.0, 0.0],
            [
                0.0,
                -inertia * cart_viscous / determinant,
                -(mass_moment**2) * gravity / determinant,
                mass_moment * pole_viscous / determinant,
            ],
            [0.0, 0.0, 0.0, 1.0],
            [
                0.0,
                mass_moment * cart_viscous / determinant,
                total_mass * mass_moment * gravity / determinant,
                -total_mass * pole_viscous / determinant,
            ],
        ],
        dtype=np.float64,
    )
    input_matrix = np.array(
        [[0.0], [inertia / determinant], [0.0], [-mass_moment / determinant]],
        dtype=np.float64,
    )
    return state_matrix, input_matrix


def compute_discrete_system(
    config: LqrConfig = LqrConfig(),
    physics: params.PhysicsParameters = params.NOMINAL_PHYSICS,
    friction: params.FrictionParameters | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    """Zero-order-hold discretization over one control period."""
    state_matrix, input_matrix = compute_linearized_system(physics, friction)
    period_seconds = 1.0 / config.control_frequency_hertz
    block = np.zeros((5, 5), dtype=np.float64)
    block[:4, :4] = state_matrix * period_seconds
    block[:4, 4:] = input_matrix * period_seconds
    exponential = linalg.expm(block)
    return exponential[:4, :4], exponential[:4, 4:]


def compute_latency_system(
    config: LqrConfig = LqrConfig(),
    physics: params.PhysicsParameters = params.NOMINAL_PHYSICS,
    friction: params.FrictionParameters | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    """Discrete system with the position integral and commands in flight appended.

    The state is ``[plant_state, integral_of_cart_position, force_k-1, ...,
    force_k-latency]``; the force chosen now enters at the end of the queue
    and reaches the plant after ``latency_control_periods`` periods.
    """
    state_matrix, input_matrix = compute_discrete_system(config, physics, friction)
    latency = config.latency_control_periods
    size = INTEGRAL_INDEX + 1 + latency
    augmented_state_matrix = np.zeros((size, size), dtype=np.float64)
    augmented_input_matrix = np.zeros((size, 1), dtype=np.float64)
    augmented_state_matrix[:4, :4] = state_matrix
    augmented_state_matrix[INTEGRAL_INDEX, INTEGRAL_INDEX] = 1.0
    augmented_state_matrix[INTEGRAL_INDEX, 0] = 1.0 / config.control_frequency_hertz
    if latency == 0:
        augmented_input_matrix[:4, :] = input_matrix
        return augmented_state_matrix, augmented_input_matrix
    # The plant sees the oldest command; the queue shifts toward it.
    augmented_state_matrix[:4, size - 1 : size] = input_matrix
    for queue_index in range(latency - 1):
        augmented_state_matrix[
            INTEGRAL_INDEX + 2 + queue_index, INTEGRAL_INDEX + 1 + queue_index
        ] = 1.0
    augmented_input_matrix[INTEGRAL_INDEX + 1, 0] = 1.0
    return augmented_state_matrix, augmented_input_matrix


def _state_cost_matrix(config: LqrConfig, size: int) -> np.ndarray:
    """Diagonal cost on the plant state and the integral; commands in flight are free."""
    cost = np.zeros(size, dtype=np.float64)
    cost[: INTEGRAL_INDEX + 1] = [
        config.cart_position_cost,
        config.cart_velocity_cost,
        config.pole_angle_cost,
        config.pole_angular_velocity_cost,
        config.cart_position_integral_cost,
    ]
    return np.diag(cost)


def solve_lqr(
    config: LqrConfig = LqrConfig(),
    physics: params.PhysicsParameters = params.NOMINAL_PHYSICS,
    friction: params.FrictionParameters | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    """Return the gain row and the cost-to-go matrix of the augmented system."""
    state_matrix, input_matrix = compute_latency_system(config, physics, friction)
    state_cost = _state_cost_matrix(config, state_matrix.shape[0])
    input_cost = np.array([[config.force_cost]], dtype=np.float64)
    riccati_solution = linalg.solve_discrete_are(
        state_matrix, input_matrix, state_cost, input_cost
    )
    gain_matrix = np.linalg.solve(
        input_cost + input_matrix.T @ riccati_solution @ input_matrix,
        input_matrix.T @ riccati_solution @ state_matrix,
    )
    return gain_matrix.reshape(-1), riccati_solution


def compute_lqr_gains(
    config: LqrConfig = LqrConfig(),
    physics: params.PhysicsParameters = params.NOMINAL_PHYSICS,
    friction: params.FrictionParameters | None = None,
) -> np.ndarray:
    """Discrete LQR gains ``K`` for ``force = -K @ [state, integral, forces in flight]``.

    The first four entries act on ``[cart_position_meters,
    cart_velocity_meters_per_second, pole_angle_radians,
    pole_angular_velocity_radians_per_second]``, the fifth on the integral of
    the cart position error in meter-seconds, the rest on the previous forces
    in newtons, newest first. Every entry is in physical units. ``friction``
    overrides the friction of ``physics``.
    """
    return solve_lqr(config, physics, friction)[0]


def force_gain_margin(
    gains: np.ndarray,
    config: LqrConfig = LqrConfig(),
    physics: params.PhysicsParameters = params.NOMINAL_PHYSICS,
    step: float = 0.01,
    max_scale: float = 20.0,
) -> tuple[float, float]:
    """Lowest and highest force scale for which the gains keep the loop stable."""
    state_matrix, input_matrix = compute_latency_system(config, physics)
    feedback = input_matrix @ gains.reshape(1, -1)

    def is_stable(scale: float) -> bool:
        return np.max(np.abs(np.linalg.eigvals(state_matrix - scale * feedback))) < 1.0

    lowest = 1.0
    while lowest - step > 0.0 and is_stable(lowest - step):
        lowest -= step
    highest = 1.0
    while highest + step <= max_scale and is_stable(highest + step):
        highest += step
    return lowest, highest


def physical_gain_table(
    config: LqrConfig = LqrConfig(),
    physics: params.PhysicsParameters = params.NOMINAL_PHYSICS,
) -> dict[str, float]:
    """Gains in physical units, named for a firmware header export."""
    gains = compute_lqr_gains(config, physics)
    table = {
        "cart_position_newtons_per_meter": float(gains[0]),
        "cart_velocity_newtons_per_meter_per_second": float(gains[1]),
        "pole_angle_newtons_per_radian": float(gains[2]),
        "pole_angular_velocity_newtons_per_radian_per_second": float(gains[3]),
    }
    table["cart_position_integral_newtons_per_meter_second"] = float(gains[INTEGRAL_INDEX])
    for queue_index, gain in enumerate(gains[INTEGRAL_INDEX + 1 :]):
        table[f"previous_force_{queue_index + 1}_newtons_per_newton"] = float(gain)
    table["max_force_newtons"] = float(params.MAX_FORCE_NEWTONS)
    table["control_frequency_hertz"] = float(config.control_frequency_hertz)
    return table


class LqrSwingUpController:
    """Combined swing-up and LQR stabilizing controller with a rail guard."""

    def __init__(
        self,
        config: LqrConfig | None = None,
        physics: params.PhysicsParameters = params.NOMINAL_PHYSICS,
        friction: params.FrictionParameters | None = None,
    ) -> None:
        physics = _with_friction(physics, friction)
        self._config = LqrConfig() if config is None else config
        self._gains, _ = solve_lqr(self._config, physics)
        self._model = rig_model(physics)
        self._manifold_rate_per_second = catch_manifold_rate_per_second(self._model)
        self._effective_length_meters = pole_effective_length_meters(self._model)
        self._lqr_active = False
        self._position_integral_meter_seconds = 0.0
        self._previous_forces_newtons = self._empty_force_queue()
        self._potential_energy_scale = (
            self._model.pole_mass_moment_kilogram_meters
            * params.GRAVITY_METERS_PER_SECOND_SQUARED
        )

    @property
    def gains(self) -> np.ndarray:
        """LQR gains ``[k_pos, k_vel, k_angle, k_ang_vel, k_force_1, ...]``."""
        return self._gains.copy()

    @property
    def is_lqr_active(self) -> bool:
        """Whether the controller is currently in the LQR stabilization phase."""
        return self._lqr_active

    def reset(self) -> None:
        """Reset phase hysteresis and the command queue for a new episode."""
        self._lqr_active = False
        self._position_integral_meter_seconds = 0.0
        self._previous_forces_newtons = self._empty_force_queue()

    def force_newtons(
        self,
        state: CartPoleState,
        target_cart_position_meters: float = 0.0,
    ) -> float:
        """Compute the desired horizontal cart force in newtons."""
        clamped_target_meters = float(
            np.clip(
                target_cart_position_meters,
                -params.CART_CENTER_TRAVEL_LIMIT_METERS,
                params.CART_CENTER_TRAVEL_LIMIT_METERS,
            )
        )
        guard_force = self._rail_guard_force_newtons(state)
        if guard_force is not None:
            self._lqr_active = False
            self._push_force(guard_force)
            return guard_force
        wrapped_angle = wrap_angle_radians(state.pole_angle_radians)
        plant_error = np.array(
            [
                state.cart_position_meters - clamped_target_meters,
                state.cart_velocity_meters_per_second,
                wrapped_angle,
                state.pole_angular_velocity_radians_per_second,
            ],
            dtype=np.float64,
        )
        if self._lqr_active:
            if abs(wrapped_angle) > self._config.switch_to_swing_up_angle_radians:
                self._lqr_active = False
        elif self._can_catch(plant_error):
            self._lqr_active = True
            self._position_integral_meter_seconds = 0.0

        if self._lqr_active:
            full_error = np.concatenate(
                [
                    plant_error,
                    [self._position_integral_meter_seconds],
                    np.array(self._previous_forces_newtons),
                ]
            )
            raw_force = float(-self._gains @ full_error)
            self._integrate_position_error(plant_error[0])
        else:
            raw_force = self._swing_up_force_newtons(
                state, wrapped_angle, clamped_target_meters
            )
        design_force = float(
            np.clip(raw_force, -params.MAX_FORCE_NEWTONS, params.MAX_FORCE_NEWTONS)
        )
        self._push_force(design_force)
        return float(
            np.clip(
                design_force + self._friction_compensation_newtons(state, design_force),
                -params.MAX_FORCE_NEWTONS,
                params.MAX_FORCE_NEWTONS,
            )
        )

    def force_command(
        self,
        state: CartPoleState,
        target_cart_position_meters: float = 0.0,
    ) -> float:
        """Compute normalized force command in ``[-1.0, 1.0]`` for ``CartPoleEnv``."""
        command = self.force_newtons(state, target_cart_position_meters) / params.MAX_FORCE_NEWTONS
        dead_zone_duty = self._config.dead_zone_compensation_duty
        if dead_zone_duty > 0.0:
            command += dead_zone_duty * float(np.clip(command / dead_zone_duty, -1.0, 1.0))
        return float(np.clip(command, -1.0, 1.0))

    def _integrate_position_error(self, position_error_meters: float) -> None:
        """Accumulate the cart position error, bounded against windup."""
        limit = self._config.cart_position_integral_limit_meter_seconds
        self._position_integral_meter_seconds = float(
            np.clip(
                self._position_integral_meter_seconds
                + position_error_meters / self._config.control_frequency_hertz,
                -limit,
                limit,
            )
        )

    def _can_catch(self, plant_error: np.ndarray) -> bool:
        """Whether LQR can catch the pole: the cart can reach the speed and place it needs."""
        angle = plant_error[2]
        manifold_rate = self._manifold_rate_per_second
        needed_cart_speed = plant_error[1] + self._effective_length_meters * (
            plant_error[3] + manifold_rate * angle
        )
        landing_position = plant_error[0] + needed_cart_speed / manifold_rate
        speed_limit = (
            self._config.catch_speed_fraction * params.MOTOR_NO_LOAD_CART_SPEED_METERS_PER_SECOND
        )
        travel_limit = (
            self._config.catch_travel_fraction * params.CART_CENTER_TRAVEL_LIMIT_METERS
        )
        return (
            abs(angle) <= self._config.switch_to_lqr_angle_radians
            and abs(needed_cart_speed) < speed_limit
            and abs(landing_position) < travel_limit
        )

    def _rail_guard_force_newtons(self, state: CartPoleState) -> float | None:
        """Full braking force when the cart heads for the rail end too fast, else ``None``."""
        config = self._config
        position = state.cart_position_meters
        velocity = state.cart_velocity_meters_per_second
        stopping_distance = (
            velocity**2 / (2.0 * config.rail_guard_braking_deceleration_meters_per_second_squared)
            + abs(velocity) * config.rail_guard_reaction_time_seconds
        )
        if (
            position * velocity > 0.0
            and abs(position) + stopping_distance > config.rail_guard_position_meters
        ):
            return -math.copysign(params.MAX_FORCE_NEWTONS, velocity)
        return None

    def _push_force(self, design_force_newtons: float) -> None:
        """Store the design force as the newest command in flight."""
        # With latency 0 the queue is empty and there is nothing to shift.
        if self._previous_forces_newtons:
            # Newest first: the last entry is the one reaching the plant next.
            self._previous_forces_newtons.appendleft(design_force_newtons)
            self._previous_forces_newtons.pop()

    def _empty_force_queue(self) -> deque[float]:
        """Queue of commands in flight, all zero."""
        return deque([0.0] * self._config.latency_control_periods)

    def _friction_compensation_newtons(
        self, state: CartPoleState, design_force_newtons: float
    ) -> float:
        """Feed forward the cart friction; near standstill follow the requested push."""
        speed = state.cart_velocity_meters_per_second
        if abs(speed) >= self._config.friction_compensation_speed_meters_per_second:
            ramp = math.copysign(1.0, speed)
        else:
            ramp = float(
                np.clip(
                    design_force_newtons
                    / self._config.friction_compensation_force_ramp_newtons,
                    -1.0,
                    1.0,
                )
            )
        friction_newtons = (
            self._model.cart_dry_newtons * ramp
            + self._model.cart_viscous_newton_seconds_per_meter * speed
        )
        return self._config.friction_compensation_fraction * friction_newtons

    def _swing_up_force_newtons(
        self,
        state: CartPoleState,
        wrapped_angle: float,
        target_cart_position_meters: float,
    ) -> float:
        """Force that tracks the cart speed reference of the energy pump."""
        config = self._config
        angular_velocity = state.pole_angular_velocity_radians_per_second
        velocity = state.cart_velocity_meters_per_second
        inertia = self._model.pole_inertia_about_pivot_kilogram_square_meters
        normalized_energy = (
            0.5 * inertia * angular_velocity**2
            + self._potential_energy_scale * (math.cos(wrapped_angle) - 1.0)
        ) / self._potential_energy_scale
        speed_limit = config.swing_up_speed_limit_meters_per_second
        if (
            abs(angular_velocity) < config.swing_up_still_angular_speed_radians_per_second
            and abs(wrapped_angle) > config.swing_up_still_angle_radians
        ):
            away_from_rail = -1.0 if state.cart_position_meters > 0.0 else 1.0
            reference_speed = away_from_rail * 0.5 * speed_limit
        else:
            position_error = state.cart_position_meters - target_cart_position_meters
            pump_direction = math.sin(wrapped_angle) + (
                config.swing_up_angular_velocity_lead_seconds
                * angular_velocity
                * math.cos(wrapped_angle)
            )
            reference_speed = float(
                np.clip(
                    config.swing_up_energy_speed_gain_meters_per_second
                    * (normalized_energy - config.swing_up_energy_target)
                    * pump_direction
                    - config.swing_up_centering_gain_per_second * position_error,
                    -speed_limit,
                    speed_limit,
                )
            )
        return (
            self._model.total_translating_mass_kilograms
            * config.swing_up_speed_tracking_gain_per_second
            * (reference_speed - velocity)
        )
