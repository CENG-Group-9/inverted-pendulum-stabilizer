"""Cart-pole environment backed by MuJoCo.

Conventions
-----------
* Lengths are meters, masses kilograms, times seconds and angles radians.
* The cart slides along a one meter track. A cart position of zero is the
  middle of the track.
* The pole is a hinge on the cart. An angle of 0 rad points the pole straight
  up, an angle of pi rad lets it hang straight down.
* The action is a normalized force command in ``[-1, 1]``; 1.0 requests
  ``MAX_FORCE_NEWTONS``, the motor stall force. It passes a PWM dead zone and a
  latency queue before it reaches the motor.
* With ``motor_speed_limit`` the applied force is also limited by the linear
  torque-speed curve of the DC motor at the current cart velocity.
* With ``sensor_model`` the observation comes from quantized encoder counts and
  filtered finite-difference velocities, as the microcontroller would see them.
* The observation is
  ``[cart_position / travel_limit, cos(angle), sin(angle), cart_velocity,
  pole_angular_velocity, previous_action]``.
* With ``randomize_physics`` every reset draws masses, friction, motor, latency
  and sensor errors from the ranges in ``params``.

This module owns the physics only. A controller reads :meth:`CartPoleEnv.state`
and feeds a force command back into :meth:`CartPoleEnv.step`, so the same
environment runs an LQR controller and an RL policy:

    force_command = lqr_controller.force_command(env.state())
    env.step([force_command])  # LQR

    action, _ = policy.predict(observation)
    env.step(action)  # RL

Run from ``src/models`` so that ``simulation`` can be imported:

    from simulation.env import CartPoleEnv
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from typing import Any

import gymnasium as gym
import mujoco
import numpy as np
from gymnasium import spaces

from simulation import params


@dataclass(frozen=True)
class CartPoleState:
    """Full physical state of the rig, in SI units."""

    cart_position_meters: float
    pole_angle_radians: float
    cart_velocity_meters_per_second: float
    pole_angular_velocity_radians_per_second: float


def wrap_angle_radians(angle_radians: float) -> float:
    """Return the equivalent angle in ``[-pi, pi)``."""
    return (angle_radians + math.pi) % (2 * math.pi) - math.pi


def motor_limited_force_newtons(
    requested_force_newtons: float,
    cart_velocity_meters_per_second: float,
    stall_force_newtons: float = params.MOTOR_STALL_FORCE_NEWTONS,
    no_load_speed_meters_per_second: float = (
        params.MOTOR_NO_LOAD_CART_SPEED_METERS_PER_SECOND
    ),
) -> float:
    """Limit a requested force by the DC-motor torque-speed curve."""
    speed_fraction = cart_velocity_meters_per_second / no_load_speed_meters_per_second
    lowest_force_newtons = -stall_force_newtons * (1.0 + speed_fraction)
    highest_force_newtons = stall_force_newtons * (1.0 - speed_fraction)
    return min(max(requested_force_newtons, lowest_force_newtons), highest_force_newtons)


def build_model_xml() -> str:
    """Return the MuJoCo XML description of the rig."""
    cart_half_width = params.CART_WIDTH_METERS / 2
    cart_half_depth = params.CART_DEPTH_METERS / 2
    cart_half_height = params.CART_HEIGHT_METERS / 2
    travel_limit = params.CART_CENTER_TRAVEL_LIMIT_METERS
    cart_mass = params.CART_MASS_KILOGRAMS
    cart_inertia = (
        cart_mass / 12 * (params.CART_DEPTH_METERS**2 + params.CART_HEIGHT_METERS**2),
        cart_mass / 12 * (params.CART_WIDTH_METERS**2 + params.CART_HEIGHT_METERS**2),
        cart_mass / 12 * (params.CART_WIDTH_METERS**2 + params.CART_DEPTH_METERS**2),
    )
    pole = params.POLE_ASSEMBLY
    pole_inertia = pole.inertia_about_center_of_mass_kilogram_square_meters
    hub_half_width = params.POLE_HUB_WIDTH_METERS / 2
    hub_half_height = params.POLE_HUB_HEIGHT_METERS / 2
    return f"""<mujoco model="cart_pole">
  <option timestep="{params.PHYSICS_TIMESTEP_SECONDS}"
          gravity="0 0 -{params.GRAVITY_METERS_PER_SECOND_SQUARED}"
          integrator="RK4"/>
  <!-- Both moving bodies carry an explicit inertial; geoms are only visuals. -->
  <compiler inertiafromgeom="auto"/>
  <!-- No contacts: the pole never touches the cart or a table in this model. -->
  <default>
    <geom contype="0" conaffinity="0"/>
  </default>
  <worldbody>
    <!-- The track is drawn only: the worldbody is static and has no contacts. -->
    <geom name="rail" type="box" size="{params.TRACK_LENGTH_METERS / 2} 0.012 0.004"
          pos="0 0 -0.024" rgba="0.45 0.47 0.52 1"/>
    <geom name="rail_start_margin" type="box"
          size="{params.TRACK_EDGE_MARGIN_METERS / 2} 0.014 0.004"
          pos="{-(params.TRACK_LENGTH_METERS - params.TRACK_EDGE_MARGIN_METERS) / 2} 0 -0.024"
          rgba="0.85 0.45 0.45 1"/>
    <geom name="rail_end_margin" type="box"
          size="{params.TRACK_EDGE_MARGIN_METERS / 2} 0.014 0.004"
          pos="{(params.TRACK_LENGTH_METERS - params.TRACK_EDGE_MARGIN_METERS) / 2} 0 -0.024"
          rgba="0.85 0.45 0.45 1"/>
    <body name="cart">
      <!-- The joint limit is a backstop; the episode ends at the same place. -->
      <joint name="cart_slide" type="slide" axis="1 0 0" limited="true"
             range="{-travel_limit} {travel_limit}" solreflimit="0.005 1"
             armature="{params.DRIVE_REFLECTED_MASS_KILOGRAMS}"/>
      <inertial pos="0 0 0" mass="{cart_mass}"
                diaginertia="{cart_inertia[0]} {cart_inertia[1]} {cart_inertia[2]}"/>
      <geom name="cart_body" type="box"
            size="{cart_half_width} {cart_half_depth} {cart_half_height}"
            rgba="0.24 0.55 0.85 1"/>
      <body name="pole">
        <!-- Positive angles rotate the pole towards +x. No angle limit. -->
        <joint name="pole_hinge" type="hinge" axis="0 1 0"/>
        <!-- Planar dynamics only use the inertia about the y axis (middle value). -->
        <inertial pos="0 0 {pole.center_of_mass_from_pivot_meters}"
                  mass="{pole.mass_kilograms}"
                  diaginertia="{pole_inertia} {pole_inertia}
                               {params.POLE_AXIAL_INERTIA_KILOGRAM_SQUARE_METERS}"/>
        <geom name="pole_hub" type="box"
              size="{hub_half_width} {hub_half_width} {hub_half_height}"
              pos="0 0 {params.POLE_HUB_CENTER_HEIGHT_METERS}"
              rgba="0.70 0.72 0.76 1"/>
        <geom name="pole_rod" type="cylinder"
              fromto="0 0 {params.POLE_ROD_START_HEIGHT_METERS} 0 0 {pole.tip_height_meters}"
              size="{params.POLE_RADIUS_METERS}" rgba="0.95 0.76 0.30 1"/>
        <geom name="pole_tip_disk" type="cylinder"
              size="{params.POLE_TIP_DISK_RADIUS_METERS}
                    {params.POLE_TIP_DISK_THICKNESS_METERS / 2}"
              pos="0 0 {pole.tip_height_meters}" rgba="0.80 0.60 0.20 1"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <!-- Control 1.0 pushes along +x with MAX_FORCE_NEWTONS (motor stall force). -->
    <motor joint="cart_slide" gear="{params.MAX_FORCE_NEWTONS}"
           ctrllimited="true" ctrlrange="-1 1"/>
  </actuator>
</mujoco>
"""


class CartPoleEnv(gym.Env):
    """Swing-up and balancing task for the cart-pole rig.

    Args:
        randomize_friction: Draw a new friction configuration on every reset.
        friction: Friction used when ``randomize_friction`` is false; replaces
            the friction of ``physics``.
        terminate_on_pole_angle_radians: End the episode when the pole leaves
            this angle around upright. ``None`` never ends on the angle, which
            is what swing-up training needs.
        motor_speed_limit: Limit the applied force by the motor torque-speed
            curve at the current cart velocity. False is an ideal force source.
        randomize_physics: Draw masses, friction, motor, latency and sensor
            errors on every reset. Includes everything ``randomize_friction``
            does.
        sensor_model: Observe quantized, filtered measurements instead of the
            true state.
        physics: Parameters used when nothing is randomized.
    """

    metadata = {"render_modes": []}

    def __init__(
        self,
        randomize_friction: bool = False,
        friction: params.FrictionParameters | None = None,
        terminate_on_pole_angle_radians: float | None = None,
        motor_speed_limit: bool = True,
        randomize_physics: bool = False,
        sensor_model: bool = True,
        physics: params.PhysicsParameters = params.NOMINAL_PHYSICS,
    ) -> None:
        self._physics_steps_per_action = self._checked_physics_steps_per_action()
        self._max_control_steps = round(
            params.EPISODE_DURATION_SECONDS * params.CONTROL_FREQUENCY_HERTZ
        )

        self._model = mujoco.MjModel.from_xml_string(build_model_xml())
        self._data = mujoco.MjData(self._model)

        self._cart_position_address = self._model.joint("cart_slide").qposadr[0]
        self._pole_angle_address = self._model.joint("pole_hinge").qposadr[0]
        self._cart_velocity_address = self._model.joint("cart_slide").dofadr[0]
        self._pole_velocity_address = self._model.joint("pole_hinge").dofadr[0]
        self._cart_body_id = self._model.body("cart").id
        self._pole_body_id = self._model.body("pole").id
        self._rod_geom_id = self._model.geom("pole_rod").id
        self._tip_disk_geom_id = self._model.geom("pole_tip_disk").id
        self._compiled_cart_inertia = self._model.body_inertia[self._cart_body_id].copy()
        self._tip_disk_color = self._model.geom_rgba[self._tip_disk_geom_id].copy()

        self._randomize_friction = randomize_friction
        self._randomize_physics = randomize_physics
        self._sensor_model = sensor_model
        self._nominal_physics = (
            physics if friction is None else replace(physics, friction=friction)
        )
        self._physics = self._nominal_physics
        self._terminate_on_pole_angle_radians = terminate_on_pole_angle_radians
        self._motor_speed_limit = motor_speed_limit
        self._elapsed_control_steps = 0

        self._command_queue: list[float] = []
        self._previous_action = 0.0
        self._measured_state = CartPoleState(0.0, 0.0, 0.0, 0.0)
        self._previous_cart_counts = 0
        self._previous_pole_counts = 0

        self._apply_physics(self._nominal_physics)

        self.action_space = spaces.Box(
            low=-1.0, high=1.0, shape=(1,), dtype=np.float32
        )
        self.observation_space = spaces.Box(
            low=-np.inf, high=np.inf, shape=(6,), dtype=np.float32
        )

    @staticmethod
    def _checked_physics_steps_per_action() -> int:
        """Return how many physics steps one control step takes."""
        control_period_seconds = 1.0 / params.CONTROL_FREQUENCY_HERTZ
        physics_steps = control_period_seconds / params.PHYSICS_TIMESTEP_SECONDS
        if not math.isclose(physics_steps, round(physics_steps)):
            raise ValueError(
                "the control period must be a whole number of physics steps, "
                f"got {physics_steps}"
            )
        return round(physics_steps)

    def state(self) -> CartPoleState:
        """Return the current true physical state."""
        return CartPoleState(
            cart_position_meters=float(
                self._data.qpos[self._cart_position_address]
            ),
            pole_angle_radians=float(self._data.qpos[self._pole_angle_address]),
            cart_velocity_meters_per_second=float(
                self._data.qvel[self._cart_velocity_address]
            ),
            pole_angular_velocity_radians_per_second=float(
                self._data.qvel[self._pole_velocity_address]
            ),
        )

    def measured_state(self) -> CartPoleState:
        """Return the state as the sensors report it."""
        return self._measured_state

    @property
    def active_friction(self) -> params.FrictionParameters:
        """Friction configuration used by the current episode."""
        return self._physics.friction

    @property
    def active_physics(self) -> params.PhysicsParameters:
        """Physical parameters used by the current episode."""
        return self._physics

    @property
    def model(self) -> mujoco.MjModel:
        """MuJoCo model, shared with viewers and diagnostics."""
        return self._model

    @property
    def data(self) -> mujoco.MjData:
        """MuJoCo data, shared with viewers and diagnostics."""
        return self._data

    def reset(
        self,
        *,
        seed: int | None = None,
        options: dict[str, Any] | None = None,
    ) -> tuple[np.ndarray, dict[str, Any]]:
        """Start a new episode.

        With no options the pole starts hanging down and the cart near the
        middle, both with a small random offset. Options override either start
        value exactly:

        * ``pole_angle_radians``
        * ``cart_position_meters``
        * ``pole_angular_velocity_radians_per_second`` (default 0)
        * ``cart_velocity_meters_per_second`` (default 0)
        """
        super().reset(seed=seed)
        mujoco.mj_resetData(self._model, self._data)
        self._apply_physics(self._sample_physics())

        options = {} if options is None else options
        unknown_options = set(options) - {
            "pole_angle_radians",
            "cart_position_meters",
            "pole_angular_velocity_radians_per_second",
            "cart_velocity_meters_per_second",
        }
        if unknown_options:
            raise ValueError(f"unknown reset options: {sorted(unknown_options)}")

        pole_angle_radians = options.get("pole_angle_radians")
        if pole_angle_radians is None:
            noise = params.INITIAL_POLE_ANGLE_NOISE_RADIANS
            pole_angle_radians = params.POLE_ANGLE_HANGING_RADIANS + float(
                self.np_random.uniform(-noise, noise)
            )

        cart_position_meters = options.get("cart_position_meters")
        if cart_position_meters is None:
            noise = params.INITIAL_CART_POSITION_NOISE_METERS
            cart_position_meters = float(self.np_random.uniform(-noise, noise))

        self._data.qpos[self._cart_position_address] = float(cart_position_meters)
        self._data.qpos[self._pole_angle_address] = float(pole_angle_radians)
        self._data.qvel[self._cart_velocity_address] = float(
            options.get("cart_velocity_meters_per_second", 0.0)
        )
        self._data.qvel[self._pole_velocity_address] = float(
            options.get("pole_angular_velocity_radians_per_second", 0.0)
        )
        mujoco.mj_forward(self._model, self._data)

        self._elapsed_control_steps = 0
        self._command_queue = [0.0] * self._physics.latency_control_periods
        self._previous_action = 0.0
        self._start_measurement()
        return self._observation(), {}

    def step(
        self, action: np.ndarray | float
    ) -> tuple[np.ndarray, float, bool, bool, dict[str, Any]]:
        """Advance the simulation by one control period.

        Args:
            action: Force command in ``[-1, 1]``, either a scalar or a shape
                ``(1,)`` array.

        Returns:
            Observation, reward, terminated, truncated and info. Info carries
            the true and the measured state, the applied force, whether the
            pole is upright and why the episode ended.
        """
        force_command = self._validated_force_command(action)
        delayed_command = self._delayed_command(force_command)
        requested_force_newtons = delayed_command * params.MAX_FORCE_NEWTONS
        applied_force_newtons = requested_force_newtons
        for _ in range(self._physics_steps_per_action):
            if self._motor_speed_limit:
                applied_force_newtons = motor_limited_force_newtons(
                    requested_force_newtons,
                    float(self._data.qvel[self._cart_velocity_address]),
                    self._physics.motor_stall_force_newtons,
                    self._physics.motor_no_load_speed_meters_per_second,
                )
            self._data.ctrl[0] = applied_force_newtons / params.MAX_FORCE_NEWTONS
            mujoco.mj_step(self._model, self._data)
        self._elapsed_control_steps += 1
        self._previous_action = force_command

        state = self.state()
        self._update_measurement(state)
        is_upright = (
            abs(wrap_angle_radians(state.pole_angle_radians))
            <= params.UPRIGHT_ANGLE_TOLERANCE_RADIANS
        )
        terminated, termination_reason = self._termination(state)
        truncated = (
            not terminated and self._elapsed_control_steps >= self._max_control_steps
        )
        if truncated:
            termination_reason = "time_limit"

        reward = self._reward(
            state, applied_force_newtons / params.MAX_FORCE_NEWTONS
        )
        info = {
            "applied_force_newtons": applied_force_newtons,
            "state": state,
            "measured_state": self._measured_state,
            "is_upright": is_upright,
            "termination_reason": termination_reason,
        }
        return self._observation(), reward, terminated, truncated, info

    def _delayed_command(self, force_command: float) -> float:
        """Pass a command through the PWM dead zone and the latency queue."""
        if abs(force_command) < self._physics.dead_zone_duty:
            force_command = 0.0
        self._command_queue.append(force_command)
        return self._command_queue.pop(0)

    def _observation(self) -> np.ndarray:
        """Normalized observation, from the sensors or from the true state."""
        state = self._measured_state if self._sensor_model else self.state()
        return np.array(
            [
                state.cart_position_meters / params.CART_CENTER_TRAVEL_LIMIT_METERS,
                math.cos(state.pole_angle_radians),
                math.sin(state.pole_angle_radians),
                state.cart_velocity_meters_per_second,
                state.pole_angular_velocity_radians_per_second,
                self._previous_action,
            ],
            dtype=np.float32,
        )

    def _start_measurement(self) -> None:
        """Take the first sensor reading of an episode.

        The velocity estimates start at the true start velocities (zero unless a
        reset option sets them), as if the filter had been running already.
        """
        state = self.state()
        self._previous_cart_counts = self._cart_counts(state.cart_position_meters)
        self._previous_pole_counts = self._pole_counts(state.pole_angle_radians, 0.0)
        self._measured_state = CartPoleState(
            cart_position_meters=(
                self._previous_cart_counts * params.SENSOR_CART_POSITION_RESOLUTION_METERS
            ),
            pole_angle_radians=(
                self._previous_pole_counts * params.SENSOR_POLE_ANGLE_RESOLUTION_RADIANS
            ),
            cart_velocity_meters_per_second=state.cart_velocity_meters_per_second,
            pole_angular_velocity_radians_per_second=(
                state.pole_angular_velocity_radians_per_second
            ),
        )

    def _update_measurement(self, state: CartPoleState) -> None:
        """Read the encoders and filter the finite-difference velocities."""
        control_period_seconds = 1.0 / params.CONTROL_FREQUENCY_HERTZ
        angle_noise_radians = 0.0
        if self._physics.extra_angle_noise_radians > 0.0:
            angle_noise_radians = float(
                self.np_random.normal(0.0, self._physics.extra_angle_noise_radians)
            )
        cart_counts = self._cart_counts(state.cart_position_meters)
        pole_counts = self._pole_counts(state.pole_angle_radians, angle_noise_radians)
        cart_resolution = params.SENSOR_CART_POSITION_RESOLUTION_METERS
        pole_resolution = params.SENSOR_POLE_ANGLE_RESOLUTION_RADIANS
        raw_cart_velocity = (
            (cart_counts - self._previous_cart_counts)
            * cart_resolution
            / control_period_seconds
        )
        raw_pole_velocity = (
            (pole_counts - self._previous_pole_counts)
            * pole_resolution
            / control_period_seconds
        )
        filter_time_constant_seconds = 1.0 / (
            2 * math.pi * params.SENSOR_VELOCITY_FILTER_CUTOFF_HERTZ
        )
        smoothing = control_period_seconds / (
            control_period_seconds + filter_time_constant_seconds
        )
        previous = self._measured_state
        self._measured_state = CartPoleState(
            cart_position_meters=cart_counts * cart_resolution,
            pole_angle_radians=pole_counts * pole_resolution,
            cart_velocity_meters_per_second=(
                previous.cart_velocity_meters_per_second
                + smoothing
                * (raw_cart_velocity - previous.cart_velocity_meters_per_second)
            ),
            pole_angular_velocity_radians_per_second=(
                previous.pole_angular_velocity_radians_per_second
                + smoothing
                * (
                    raw_pole_velocity
                    - previous.pole_angular_velocity_radians_per_second
                )
            ),
        )
        self._previous_cart_counts = cart_counts
        self._previous_pole_counts = pole_counts

    @staticmethod
    def _cart_counts(cart_position_meters: float) -> int:
        """Quantize the cart position to motor Hall encoder counts."""
        return round(cart_position_meters / params.SENSOR_CART_POSITION_RESOLUTION_METERS)

    def _pole_counts(self, pole_angle_radians: float, angle_noise_radians: float) -> int:
        """Quantize the pole angle, with mounting offset and noise, to counts."""
        shifted_angle_radians = (
            pole_angle_radians
            + self._physics.encoder_zero_offset_radians
            + angle_noise_radians
        )
        return round(shifted_angle_radians / params.SENSOR_POLE_ANGLE_RESOLUTION_RADIANS)

    def _validated_force_command(self, action: np.ndarray | float) -> float:
        """Return the action as one force command in ``[-1, 1]``."""
        values = np.asarray(action, dtype=np.float64).reshape(-1)
        if values.size != 1:
            raise ValueError(
                f"action must hold exactly one value, got {values.size}"
            )
        force_command = float(values[0])
        if not math.isfinite(force_command):
            raise ValueError(f"action must be finite, got {force_command}")
        if not -1.0 <= force_command <= 1.0:
            raise ValueError(
                f"action must lie in [-1, 1], got {force_command}"
            )
        return force_command

    def _reward(self, state: CartPoleState, force_command: float) -> float:
        """Reward of one step: upright is good, distance and effort are not."""
        upright = (1.0 + math.cos(state.pole_angle_radians)) / 2.0
        cart_position_fraction = (
            state.cart_position_meters / params.CART_CENTER_TRAVEL_LIMIT_METERS
        )
        return float(
            params.UPRIGHT_REWARD_WEIGHT * upright
            - params.CART_POSITION_PENALTY_WEIGHT * cart_position_fraction**2
            - params.FORCE_PENALTY_WEIGHT * force_command**2
        )

    def _termination(self, state: CartPoleState) -> tuple[bool, str | None]:
        """Decide whether the episode failed and why."""
        state_values = (
            state.cart_position_meters,
            state.pole_angle_radians,
            state.cart_velocity_meters_per_second,
            state.pole_angular_velocity_radians_per_second,
        )
        if not all(math.isfinite(value) for value in state_values):
            return True, "numerical_divergence"

        if abs(state.cart_position_meters) > params.CART_CENTER_TRAVEL_LIMIT_METERS:
            return True, "track_limit"

        if self._terminate_on_pole_angle_radians is not None:
            angle_error = abs(wrap_angle_radians(state.pole_angle_radians))
            if angle_error > self._terminate_on_pole_angle_radians:
                return True, "pole_fell"

        return False, None

    def _sample_physics(self) -> params.PhysicsParameters:
        """Draw the physical parameters of the next episode."""
        nominal = self._nominal_physics
        if self._randomize_physics:
            return params.PhysicsParameters(
                cart_mass_kilograms=nominal.cart_mass_kilograms
                * self._sample_range(params.CART_MASS_SCALE_RANGE),
                drive_reflected_mass_kilograms=self._sample_range(
                    params.DRIVE_REFLECTED_MASS_RANGE_KILOGRAMS
                ),
                motor_stall_force_newtons=nominal.motor_stall_force_newtons
                * self._sample_range(params.MOTOR_STALL_FORCE_SCALE_RANGE),
                motor_no_load_speed_meters_per_second=(
                    nominal.motor_no_load_speed_meters_per_second
                    * self._sample_range(params.MOTOR_NO_LOAD_SPEED_SCALE_RANGE)
                ),
                friction=self._sample_friction(),
                tip_disk_mass_kilograms=self._sample_range(
                    params.TIP_DISK_MASS_RANGE_KILOGRAMS
                ),
                rod_length_meters=nominal.rod_length_meters
                + self._sample_range(params.ROD_LENGTH_OFFSET_RANGE_METERS),
                hub_mass_kilograms=nominal.hub_mass_kilograms
                * self._sample_range(params.HUB_MASS_SCALE_RANGE),
                latency_control_periods=int(
                    self.np_random.choice(params.LATENCY_CONTROL_PERIODS_CHOICES)
                ),
                extra_angle_noise_radians=(
                    params.EXTRA_ANGLE_NOISE_STANDARD_DEVIATION_RADIANS
                ),
                encoder_zero_offset_radians=self._sample_range(
                    params.ENCODER_ZERO_OFFSET_RANGE_RADIANS
                ),
                dead_zone_duty=self._sample_range(params.DEAD_ZONE_DUTY_RANGE),
            )
        if self._randomize_friction:
            return replace(nominal, friction=self._sample_friction())
        return nominal

    def _sample_friction(self) -> params.FrictionParameters:
        """Draw one friction configuration for the next episode."""
        return params.FrictionParameters(
            cart_viscous_newton_seconds_per_meter=self._sample_range(
                params.CART_VISCOUS_FRICTION_RANGE
            ),
            cart_dry_newtons=self._sample_range(params.CART_DRY_FRICTION_RANGE),
            pole_viscous_newton_meter_seconds_per_radian=self._sample_range(
                params.POLE_VISCOUS_FRICTION_RANGE
            ),
            pole_dry_newton_meters=self._sample_range(params.POLE_DRY_FRICTION_RANGE),
        )

    def _sample_range(self, uniform_range: params.UniformRange) -> float:
        """Draw one uniform value from a range."""
        return float(self.np_random.uniform(uniform_range.lowest, uniform_range.highest))

    def _apply_physics(self, physics: params.PhysicsParameters) -> None:
        """Write the physical parameters of one episode into the MuJoCo model."""
        self._model.body_mass[self._cart_body_id] = physics.cart_mass_kilograms
        self._model.body_inertia[self._cart_body_id] = (
            self._compiled_cart_inertia
            * physics.cart_mass_kilograms
            / params.CART_MASS_KILOGRAMS
        )

        pole = params.pole_assembly(
            rod_length_meters=physics.rod_length_meters,
            hub_mass_kilograms=physics.hub_mass_kilograms,
            tip_disk_mass_kilograms=physics.tip_disk_mass_kilograms,
        )
        self._model.body_mass[self._pole_body_id] = pole.mass_kilograms
        self._model.body_ipos[self._pole_body_id] = (
            0.0,
            0.0,
            pole.center_of_mass_from_pivot_meters,
        )
        pole_inertia = pole.inertia_about_center_of_mass_kilogram_square_meters
        self._model.body_inertia[self._pole_body_id] = (
            pole_inertia,
            pole_inertia,
            params.POLE_AXIAL_INERTIA_KILOGRAM_SQUARE_METERS,
        )
        self._update_pole_visuals(pole, physics.tip_disk_mass_kilograms)

        self._model.dof_armature[self._cart_velocity_address] = (
            physics.drive_reflected_mass_kilograms
        )
        friction = physics.friction
        self._model.dof_damping[self._cart_velocity_address] = (
            friction.cart_viscous_newton_seconds_per_meter
        )
        self._model.dof_frictionloss[self._cart_velocity_address] = (
            friction.cart_dry_newtons
        )
        self._model.dof_damping[self._pole_velocity_address] = (
            friction.pole_viscous_newton_meter_seconds_per_radian
        )
        self._model.dof_frictionloss[self._pole_velocity_address] = (
            friction.pole_dry_newton_meters
        )
        # Refresh the derived constants that depend on mass and armature.
        mujoco.mj_setConst(self._model, self._data)
        self._physics = physics

    def _update_pole_visuals(
        self, pole: params.PoleAssembly, tip_disk_mass_kilograms: float
    ) -> None:
        """Move the drawn rod and tip disk to match the sampled pole."""
        rod_start = params.POLE_ROD_START_HEIGHT_METERS
        self._model.geom_size[self._rod_geom_id][1] = pole.rod_length_meters / 2
        self._model.geom_pos[self._rod_geom_id][2] = rod_start + pole.rod_length_meters / 2
        self._model.geom_pos[self._tip_disk_geom_id][2] = pole.tip_height_meters
        # A removed disk is drawn fully transparent.
        disk_alpha = 1.0 if tip_disk_mass_kilograms > 0.0 else 0.0
        self._model.geom_rgba[self._tip_disk_geom_id] = self._tip_disk_color
        self._model.geom_rgba[self._tip_disk_geom_id][3] = disk_alpha
