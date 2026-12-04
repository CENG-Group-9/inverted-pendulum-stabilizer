"""Physical parameters of the cart-pole rig, in SI units.

Lengths are meters, masses kilograms, times seconds, angles radians,
forces newtons and torques newton-meters.
"""

import math
from dataclasses import dataclass

# --- Track ---------------------------------------------------------------
# The track is one meter long. A five centimeter strip at each end is never
# used, so the cart stops before it. The strip is reported but not simulated.
TRACK_LENGTH_METERS = 1.0
TRACK_EDGE_MARGIN_METERS = 0.05
USABLE_TRACK_LENGTH_METERS = TRACK_LENGTH_METERS - 2 * TRACK_EDGE_MARGIN_METERS

CART_WIDTH_METERS = 0.10  # along the track
CART_DEPTH_METERS = 0.08  # across the track
CART_HEIGHT_METERS = 0.04

# Distance from the middle of the track to the middle of the cart at the stop.
CART_CENTER_TRAVEL_LIMIT_METERS = (
    USABLE_TRACK_LENGTH_METERS / 2 - CART_WIDTH_METERS / 2
)

# --- Cart ----------------------------------------------------------------
# Translating parts of the cart; the pole assembly is added by MuJoCo itself.
CART_PART_MASSES_KILOGRAMS = {
    "gantry_plate_pla": 0.035,  # seller listing, 3D-printed 2040 gantry plate
    "four_wheels_with_bearings": 0.064,  # seller listing
    "eccentric_spacers_bolts_nuts": 0.040,  # estimate
    "steel_u_bracket": 0.300,  # drawing Rev.A, 3 mm steel
    "two_kfl08_flange_bearings": 0.056,  # seller listing
    "encoder_e6b2": 0.100,  # datasheet
    "encoder_plate_aluminum": 0.036,  # drawing Rev.A
    "encoder_plate_studs": 0.020,  # estimate
    "brake_bridge_shoe_spring": 0.110,  # drawing Rev.A
    "belt_clamps": 0.040,  # estimate
    "limit_flag": 0.015,  # estimate
    "cable_chain_arm_moving_half_cables": 0.080,  # estimate
    "belt_moving_share": 0.015,  # estimate
}
CART_MASS_KILOGRAMS = sum(CART_PART_MASSES_KILOGRAMS.values())

# --- Pole ----------------------------------------------------------------
# The pole assembly turns about the shaft axis; heights are measured from it,
# along the rod, with +z pointing up when the pole is upright.
POLE_RADIUS_METERS = 0.003  # drawing Rev.A, aluminum rod diameter 6 mm
POLE_ROD_LENGTH_METERS = 0.330  # drawing Rev.A
POLE_ROD_START_HEIGHT_METERS = 0.013  # rod inserted about 15 mm into the hub
POLE_DENSITY_KILOGRAMS_PER_CUBIC_METER = 2700.0  # aluminum
POLE_HUB_MASS_KILOGRAMS = 0.060  # drawing Rev.A, aluminum block
POLE_HUB_WIDTH_METERS = 0.030  # across the rod, drawing Rev.A
POLE_HUB_HEIGHT_METERS = 0.040  # along the rod, drawing Rev.A
POLE_HUB_CENTER_HEIGHT_METERS = 0.008  # drawing Rev.A
POLE_TIP_DISK_MASS_KILOGRAMS = 0.035  # seller listing, optional 60x4 mm disk
POLE_TIP_DISK_RADIUS_METERS = 0.030  # drawing Rev.A
POLE_TIP_DISK_THICKNESS_METERS = 0.004  # drawing Rev.A
POLE_SHAFT_MASS_KILOGRAMS = 0.059  # 8x150 steel shaft, datasheet
POLE_SHAFT_RADIUS_METERS = 0.004  # drawing Rev.A
POLE_SHAFT_COLLARS_MASS_KILOGRAMS = 0.020  # two collars, seller listing
POLE_COUPLING_MASS_KILOGRAMS = 0.017  # 6x8 flexible coupling, seller listing
POLE_ENCODER_SHAFT_INERTIA_KILOGRAM_SQUARE_METERS = 3e-7  # datasheet
# Mass on the shaft axis: it adds weight and inertia but no gravity torque.
POLE_AXIS_MASS_KILOGRAMS = (
    POLE_SHAFT_MASS_KILOGRAMS
    + POLE_SHAFT_COLLARS_MASS_KILOGRAMS
    + POLE_COUPLING_MASS_KILOGRAMS
)
# Collars and coupling add mass only; their own inertia is negligible here.
POLE_AXIS_INERTIA_KILOGRAM_SQUARE_METERS = (
    0.5 * POLE_SHAFT_MASS_KILOGRAMS * POLE_SHAFT_RADIUS_METERS**2
    + POLE_ENCODER_SHAFT_INERTIA_KILOGRAM_SQUARE_METERS
)
# Spin inertia about the rod axis; it never enters the planar dynamics.
POLE_AXIAL_INERTIA_KILOGRAM_SQUARE_METERS = 1e-6


@dataclass(frozen=True)
class PoleAssembly:
    """Rigid pole assembly derived from its parts."""

    mass_kilograms: float
    center_of_mass_from_pivot_meters: float
    inertia_about_pivot_kilogram_square_meters: float
    inertia_about_center_of_mass_kilogram_square_meters: float
    tip_height_meters: float
    rod_length_meters: float


def pole_assembly(
    rod_length_meters: float = POLE_ROD_LENGTH_METERS,
    hub_mass_kilograms: float = POLE_HUB_MASS_KILOGRAMS,
    tip_disk_mass_kilograms: float = POLE_TIP_DISK_MASS_KILOGRAMS,
) -> PoleAssembly:
    """Mass, center of mass and inertia of the pole assembly about the pivot."""
    rod_mass_kilograms = (
        math.pi
        * POLE_RADIUS_METERS**2
        * rod_length_meters
        * POLE_DENSITY_KILOGRAMS_PER_CUBIC_METER
    )
    rod_center_meters = POLE_ROD_START_HEIGHT_METERS + rod_length_meters / 2
    tip_height_meters = POLE_ROD_START_HEIGHT_METERS + rod_length_meters
    # Each part: (mass, height of its center, inertia about its own center).
    parts = (
        (
            rod_mass_kilograms,
            rod_center_meters,
            rod_mass_kilograms
            * (3 * POLE_RADIUS_METERS**2 + rod_length_meters**2)
            / 12,
        ),
        (
            hub_mass_kilograms,
            POLE_HUB_CENTER_HEIGHT_METERS,
            hub_mass_kilograms
            * (POLE_HUB_WIDTH_METERS**2 + POLE_HUB_HEIGHT_METERS**2)
            / 12,
        ),
        (
            tip_disk_mass_kilograms,
            tip_height_meters,
            tip_disk_mass_kilograms
            * (
                3 * POLE_TIP_DISK_RADIUS_METERS**2
                + POLE_TIP_DISK_THICKNESS_METERS**2
            )
            / 12,
        ),
        (
            POLE_AXIS_MASS_KILOGRAMS,
            0.0,
            POLE_AXIS_INERTIA_KILOGRAM_SQUARE_METERS,
        ),
    )
    mass_kilograms = sum(mass for mass, _, _ in parts)
    center_of_mass_meters = (
        sum(mass * height for mass, height, _ in parts) / mass_kilograms
    )
    inertia_about_pivot = sum(
        own_inertia + mass * height**2 for mass, height, own_inertia in parts
    )
    return PoleAssembly(
        mass_kilograms=mass_kilograms,
        center_of_mass_from_pivot_meters=center_of_mass_meters,
        inertia_about_pivot_kilogram_square_meters=inertia_about_pivot,
        inertia_about_center_of_mass_kilogram_square_meters=(
            inertia_about_pivot - mass_kilograms * center_of_mass_meters**2
        ),
        tip_height_meters=tip_height_meters,
        rod_length_meters=rod_length_meters,
    )


POLE_ASSEMBLY = pole_assembly()
POLE_ASSEMBLY_WITHOUT_TIP_DISK = pole_assembly(tip_disk_mass_kilograms=0.0)
POLE_ASSEMBLY_MASS_KILOGRAMS = POLE_ASSEMBLY.mass_kilograms
POLE_CENTER_OF_MASS_FROM_PIVOT_METERS = POLE_ASSEMBLY.center_of_mass_from_pivot_meters
POLE_INERTIA_ABOUT_PIVOT_KILOGRAM_SQUARE_METERS = (
    POLE_ASSEMBLY.inertia_about_pivot_kilogram_square_meters
)
# Pivot to tip of the pole, used by views and diagnostics.
POLE_LENGTH_METERS = POLE_ASSEMBLY.tip_height_meters

# --- Motor and drive -----------------------------------------------------
# JGB37-520 12 V 1000 rpm DC gear motor driving a GT2 20-tooth pulley (2 mm pitch).
PULLEY_TOOTH_COUNT = 20  # drawing Rev.A
BELT_PITCH_METERS = 0.002  # GT2 belt, datasheet
PULLEY_PITCH_RADIUS_METERS = PULLEY_TOOTH_COUNT * BELT_PITCH_METERS / (2 * math.pi)
MOTOR_NO_LOAD_SPEED_REVOLUTIONS_PER_MINUTE = 1000.0  # seller listing
# One pulley revolution moves the belt, and so the cart, by teeth times pitch.
MOTOR_NO_LOAD_CART_SPEED_METERS_PER_SECOND = (
    MOTOR_NO_LOAD_SPEED_REVOLUTIONS_PER_MINUTE
    / 60.0
    * PULLEY_TOOTH_COUNT
    * BELT_PITCH_METERS
)
# 1.6 kg*cm from seller listings, unverified for our exact motor.
MOTOR_STALL_TORQUE_NEWTON_METERS = 1.6 * 0.0980665
MOTOR_STALL_FORCE_NEWTONS = (
    MOTOR_STALL_TORQUE_NEWTON_METERS / PULLEY_PITCH_RADIUS_METERS
)
# An action of 1.0 requests the motor stall force; the torque-speed curve limits it.
MAX_FORCE_NEWTONS = MOTOR_STALL_FORCE_NEWTONS

MOTOR_ROTOR_INERTIA_KILOGRAM_SQUARE_METERS = 1.5e-6  # estimate
GEARBOX_RATIO = 10.0  # seller listing, 10:1 spur gearbox
GEARBOX_INERTIA_FACTOR = 1.15  # estimate, gearbox adds 15 % to the rotor inertia
PULLEY_INERTIA_KILOGRAM_SQUARE_METERS = 5e-7  # estimate, each of two pulleys
PULLEY_COUNT = 2  # drive pulley and idler, drawing Rev.A
# Rotating inertia seen at the cart as an equivalent mass.
DRIVE_REFLECTED_MASS_KILOGRAMS = (
    MOTOR_ROTOR_INERTIA_KILOGRAM_SQUARE_METERS
    * GEARBOX_INERTIA_FACTOR
    * GEARBOX_RATIO**2
    + PULLEY_COUNT * PULLEY_INERTIA_KILOGRAM_SQUARE_METERS
) / PULLEY_PITCH_RADIUS_METERS**2

# Mass that accelerates with the cart in the nominal rig.
TOTAL_EFFECTIVE_TRANSLATING_MASS_KILOGRAMS = (
    CART_MASS_KILOGRAMS + POLE_ASSEMBLY_MASS_KILOGRAMS + DRIVE_REFLECTED_MASS_KILOGRAMS
)

# --- Sensors -------------------------------------------------------------
SENSOR_POLE_ENCODER_PULSES_PER_REVOLUTION = 600  # Omron E6B2-CWZ6C, datasheet
SENSOR_QUADRATURE_FACTOR = 4  # counting both edges of both channels
SENSOR_POLE_ENCODER_COUNTS_PER_REVOLUTION = (
    SENSOR_POLE_ENCODER_PULSES_PER_REVOLUTION * SENSOR_QUADRATURE_FACTOR
)
SENSOR_POLE_ANGLE_RESOLUTION_RADIANS = (
    2 * math.pi / SENSOR_POLE_ENCODER_COUNTS_PER_REVOLUTION
)
SENSOR_MOTOR_HALL_PULSES_PER_REVOLUTION = 11  # JGB37-520, seller listing
SENSOR_CART_ENCODER_COUNTS_PER_PULLEY_REVOLUTION = (
    SENSOR_MOTOR_HALL_PULSES_PER_REVOLUTION * SENSOR_QUADRATURE_FACTOR * GEARBOX_RATIO
)
SENSOR_CART_POSITION_RESOLUTION_METERS = (
    PULLEY_TOOTH_COUNT
    * BELT_PITCH_METERS
    / SENSOR_CART_ENCODER_COUNTS_PER_PULLEY_REVOLUTION
)
# Velocities are finite differences of the counts, low-passed once.
SENSOR_VELOCITY_FILTER_CUTOFF_HERTZ = 30.0  # estimate

# --- Control -------------------------------------------------------------
NOMINAL_LATENCY_CONTROL_PERIODS = 1  # estimate, measurement to applied action

# --- Environment ---------------------------------------------------------
GRAVITY_METERS_PER_SECOND_SQUARED = 9.81
CONTROL_FREQUENCY_HERTZ = 200
PHYSICS_TIMESTEP_SECONDS = 0.001
EPISODE_DURATION_SECONDS = 15.0

# --- Angles --------------------------------------------------------------
POLE_ANGLE_UPRIGHT_RADIANS = 0.0
POLE_ANGLE_HANGING_RADIANS = math.pi
UPRIGHT_ANGLE_TOLERANCE_RADIANS = math.radians(10.0)

# --- Initial state -------------------------------------------------------
INITIAL_POLE_ANGLE_NOISE_RADIANS = 0.05
INITIAL_CART_POSITION_NOISE_METERS = 0.02

# --- Reward --------------------------------------------------------------
UPRIGHT_REWARD_WEIGHT = 1.0
CART_POSITION_PENALTY_WEIGHT = 0.05
FORCE_PENALTY_WEIGHT = 0.01


@dataclass(frozen=True)
class FrictionParameters:
    """Friction of one rig configuration."""

    cart_viscous_newton_seconds_per_meter: float
    cart_dry_newtons: float
    pole_viscous_newton_meter_seconds_per_radian: float
    pole_dry_newton_meters: float


@dataclass(frozen=True)
class UniformRange:
    """Closed interval used for domain randomization."""

    lowest: float
    highest: float


# Kept under its old name for callers written before the wider randomization.
FrictionRange = UniformRange

# Nominal friction of the real rig, used by LQR and by evaluation runs.
NOMINAL_FRICTION = FrictionParameters(
    cart_viscous_newton_seconds_per_meter=2.0,  # estimate, belt and wheels
    cart_dry_newtons=1.5,  # estimate, gearbox and V-slot wheels
    pole_viscous_newton_meter_seconds_per_radian=1e-4,  # estimate
    pole_dry_newton_meters=0.003,  # 2 KFL08 about 1 mN*m each plus encoder 0.98 mN*m
)


@dataclass(frozen=True)
class PhysicsParameters:
    """Everything that can change from one episode to the next."""

    cart_mass_kilograms: float
    drive_reflected_mass_kilograms: float
    motor_stall_force_newtons: float
    motor_no_load_speed_meters_per_second: float
    friction: FrictionParameters
    tip_disk_mass_kilograms: float
    rod_length_meters: float
    hub_mass_kilograms: float
    latency_control_periods: int
    extra_angle_noise_radians: float
    encoder_zero_offset_radians: float
    dead_zone_duty: float


NOMINAL_PHYSICS = PhysicsParameters(
    cart_mass_kilograms=CART_MASS_KILOGRAMS,
    drive_reflected_mass_kilograms=DRIVE_REFLECTED_MASS_KILOGRAMS,
    motor_stall_force_newtons=MOTOR_STALL_FORCE_NEWTONS,
    motor_no_load_speed_meters_per_second=MOTOR_NO_LOAD_CART_SPEED_METERS_PER_SECOND,
    friction=NOMINAL_FRICTION,
    tip_disk_mass_kilograms=POLE_TIP_DISK_MASS_KILOGRAMS,
    rod_length_meters=POLE_ROD_LENGTH_METERS,
    hub_mass_kilograms=POLE_HUB_MASS_KILOGRAMS,
    latency_control_periods=NOMINAL_LATENCY_CONTROL_PERIODS,
    extra_angle_noise_radians=0.0,
    encoder_zero_offset_radians=0.0,
    dead_zone_duty=0.0,
)

# Ranges the RL policy is trained on, drawn uniformly once per episode.
CART_VISCOUS_FRICTION_RANGE = UniformRange(0.5, 8.0)
CART_DRY_FRICTION_RANGE = UniformRange(0.5, 3.0)
POLE_VISCOUS_FRICTION_RANGE = UniformRange(1e-5, 1e-3)
POLE_DRY_FRICTION_RANGE = UniformRange(0.001, 0.005)  # estimate from parts (KFL08 contact seals + E6B2 <= 0.98 mN m), not measured
CART_MASS_SCALE_RANGE = UniformRange(0.8, 1.4)
DRIVE_REFLECTED_MASS_RANGE_KILOGRAMS = UniformRange(1.0, 7.0)  # rotor inertia unmeasured
MOTOR_STALL_FORCE_SCALE_RANGE = UniformRange(0.75, 1.25)
MOTOR_NO_LOAD_SPEED_SCALE_RANGE = UniformRange(0.85, 1.10)  # battery, unit spread
# The tip disk stays on: without it the rig barely balances.
TIP_DISK_MASS_RANGE_KILOGRAMS = UniformRange(0.030, 0.040)
ROD_LENGTH_OFFSET_RANGE_METERS = UniformRange(-0.005, 0.005)
HUB_MASS_SCALE_RANGE = UniformRange(0.8, 1.2)
LATENCY_CONTROL_PERIODS_CHOICES = (0, 1, 2)
EXTRA_ANGLE_NOISE_STANDARD_DEVIATION_RADIANS = math.radians(0.05)
ENCODER_ZERO_OFFSET_RANGE_RADIANS = UniformRange(
    -math.radians(0.3), math.radians(0.3)
)
DEAD_ZONE_DUTY_RANGE = UniformRange(0.0, 0.08)  # PWM duty that gives no torque
