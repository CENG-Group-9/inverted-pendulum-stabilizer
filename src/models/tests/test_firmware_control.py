"""Tests for the firmware control loop in C (src/firmware/control), against the Python models.

The C files and the generated headers are built into a shared library with gcc and called
through ctypes. Skipped as a module when gcc is missing.
"""

from __future__ import annotations

import ctypes
import math
import re
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

if shutil.which("gcc") is None:
    pytest.skip("gcc is not installed", allow_module_level=True)

from lqr.evaluate import SUCCESS_FINAL_ANGLE_RADIANS  # noqa: E402
from lqr.export_header import header_constants  # noqa: E402
from lqr.export_rig_header import DEFAULT_OUTPUT_PATH, render_header, rig_constants  # noqa: E402
from lqr.lqr import LqrSwingUpController  # noqa: E402
from simulation import params  # noqa: E402
from simulation.env import CartPoleEnv, CartPoleState, wrap_angle_radians  # noqa: E402

MODELS_DIRECTORY = Path(__file__).resolve().parents[1]
CONTROL_DIRECTORY = MODELS_DIRECTORY.parent / "firmware" / "control"
INCLUDE_DIRECTORIES = (CONTROL_DIRECTORY, MODELS_DIRECTORY / "lqr", MODELS_DIRECTORY / "rl")
SOURCE_FILES = (
    "pendulum_state_estimator.c",
    "lqr_controller.c",
    "pendulum_controller.c",
)
STRICT_FLAGS = ("-std=c99", "-Wall", "-Wextra", "-Werror", "-pedantic")

ESTIMATOR_STEPS = 400
ESTIMATOR_RELATIVE_TOLERANCE = 1e-5
ESTIMATOR_ABSOLUTE_TOLERANCE = 1e-6
COMMAND_TOLERANCE = 1e-3
CLOSED_LOOP_EPISODES = 3
RL_UPRIGHT_TOLERANCE_RADIANS = math.radians(10.0)
RL_HOLD_SECONDS = 5.0

MODE_STOP = 0
MODE_LQR = 1
MODE_RL = 2


class PendulumState(ctypes.Structure):
    _fields_ = [
        ("cart_position_meters", ctypes.c_float),
        ("cart_velocity_meters_per_second", ctypes.c_float),
        ("pole_angle_radians", ctypes.c_float),
        ("pole_angular_velocity_radians_per_second", ctypes.c_float),
    ]


class PendulumStateEstimator(ctypes.Structure):
    _fields_ = [
        ("has_previous_counts", ctypes.c_int),
        ("previous_cart_counts", ctypes.c_int32),
        ("previous_pole_counts", ctypes.c_int32),
        ("state", PendulumState),
    ]


class LqrControllerState(ctypes.Structure):
    _fields_ = [
        ("is_lqr_active", ctypes.c_int),
        ("position_integral_meter_seconds", ctypes.c_float),
        ("previous_forces_newtons", ctypes.c_float * 2),
    ]


class RlControllerState(ctypes.Structure):
    _fields_ = [("balance_engaged", ctypes.c_int), ("previous_command", ctypes.c_float)]


class PendulumController(ctypes.Structure):
    _fields_ = [
        ("mode", ctypes.c_int),
        ("lqr", LqrControllerState),
        ("rl", RlControllerState),
        ("is_travel_cut_latched", ctypes.c_int),
    ]


def _to_c_state(state: CartPoleState) -> PendulumState:
    """A Python measured state as the C struct."""
    return PendulumState(
        state.cart_position_meters,
        state.cart_velocity_meters_per_second,
        state.pole_angle_radians,
        state.pole_angular_velocity_radians_per_second,
    )


def _compile_command(extra_flags: tuple[str, ...]) -> list[str]:
    """gcc command prefix with the include paths."""
    return [
        "gcc",
        *STRICT_FLAGS,
        *[f"-I{directory}" for directory in INCLUDE_DIRECTORIES],
        *extra_flags,
    ]


@pytest.fixture(scope="module")
def firmware() -> ctypes.CDLL:
    """The control C files built into one shared library."""
    build_directory = Path(__import__("tempfile").mkdtemp(prefix="firmware_control_"))
    suffix = ".dll" if sys.platform.startswith("win") else ".so"
    library_path = build_directory / f"firmware_control{suffix}"
    command = _compile_command(("-O1", "-ffp-contract=off", "-shared", "-fPIC"))
    command += [str(CONTROL_DIRECTORY / name) for name in SOURCE_FILES]
    command += ["-o", str(library_path), "-lm"]
    result = subprocess.run(command, capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    library = ctypes.CDLL(str(library_path))

    library.pendulum_state_estimator_reset.argtypes = [ctypes.POINTER(PendulumStateEstimator)]
    library.pendulum_state_estimator_reset.restype = None
    library.pendulum_state_estimator_update.argtypes = [
        ctypes.POINTER(PendulumStateEstimator),
        ctypes.c_int32,
        ctypes.c_int32,
    ]
    library.pendulum_state_estimator_update.restype = PendulumState
    library.lqr_controller_reset.argtypes = [ctypes.POINTER(LqrControllerState)]
    library.lqr_controller_reset.restype = None
    library.lqr_controller_step.argtypes = [
        ctypes.POINTER(LqrControllerState),
        ctypes.POINTER(PendulumState),
    ]
    library.lqr_controller_step.restype = ctypes.c_float
    library.pendulum_controller_init.argtypes = [ctypes.POINTER(PendulumController)]
    library.pendulum_controller_init.restype = None
    library.pendulum_controller_step.argtypes = [
        ctypes.POINTER(PendulumController),
        ctypes.c_int,
        ctypes.POINTER(PendulumState),
    ]
    library.pendulum_controller_step.restype = ctypes.c_float
    return library


def _counts(env: CartPoleEnv, state: CartPoleState) -> tuple[int, int]:
    """Encoder counts from the true state, derived as the simulation does."""
    cart_counts = round(state.cart_position_meters / params.SENSOR_CART_POSITION_RESOLUTION_METERS)
    shifted_angle_radians = (
        state.pole_angle_radians + env.active_physics.encoder_zero_offset_radians
    )
    pole_counts = round(shifted_angle_radians / params.SENSOR_POLE_ANGLE_RESOLUTION_RADIANS)
    return cart_counts, pole_counts


def _measured_values(state: CartPoleState) -> np.ndarray:
    return np.array(
        [
            state.cart_position_meters,
            state.cart_velocity_meters_per_second,
            state.pole_angle_radians,
            state.pole_angular_velocity_radians_per_second,
        ]
    )


def _c_values(state: PendulumState) -> np.ndarray:
    return np.array(
        [
            state.cart_position_meters,
            state.cart_velocity_meters_per_second,
            state.pole_angle_radians,
            state.pole_angular_velocity_radians_per_second,
        ]
    )


def test_every_c_file_compiles_without_warnings(tmp_path: Path) -> None:
    for name in SOURCE_FILES:
        command = _compile_command(("-c", str(CONTROL_DIRECTORY / name), "-o", str(tmp_path / "x.o")))
        result = subprocess.run(command, capture_output=True, text=True)
        assert result.returncode == 0, f"{name}: {result.stderr}"


def test_committed_rig_header_is_up_to_date() -> None:
    """Regenerate with ``python -m lqr.export_rig_header`` when this fails."""
    assert DEFAULT_OUTPUT_PATH.read_text(encoding="utf-8") == render_header()


def test_rig_header_matches_params_and_the_other_headers() -> None:
    text = DEFAULT_OUTPUT_PATH.read_text(encoding="utf-8")
    values = {
        name: float(value[:-1])
        for name, value in re.findall(r"^#define (RIG_\w+) \(([^)]+)\)$", text, re.MULTILINE)
    }
    assert set(values) == {f"RIG_{name.upper()}" for name in rig_constants()}
    assert values["RIG_CART_POSITION_RESOLUTION_METERS"] == pytest.approx(
        params.SENSOR_CART_POSITION_RESOLUTION_METERS, rel=1e-7
    )
    assert values["RIG_POLE_ANGLE_RESOLUTION_RADIANS"] == pytest.approx(
        params.SENSOR_POLE_ANGLE_RESOLUTION_RADIANS, rel=1e-7
    )
    assert values["RIG_CONTROL_PERIOD_SECONDS"] == pytest.approx(
        1.0 / params.CONTROL_FREQUENCY_HERTZ, rel=1e-7
    )
    assert values["RIG_CART_TRAVEL_LIMIT_METERS"] == pytest.approx(
        header_constants()["cart_travel_limit_meters"], rel=1e-7
    )
    rl_header = (MODELS_DIRECTORY / "rl" / "rl_policy.h").read_text(encoding="utf-8")
    rl_limit = re.search(r"#define RL_CART_TRAVEL_LIMIT_METERS \(([^)]+)f\)", rl_header)
    assert float(rl_limit.group(1)) == pytest.approx(values["RIG_CART_TRAVEL_LIMIT_METERS"])


def test_estimator_matches_the_simulated_sensors(firmware: ctypes.CDLL) -> None:
    env = CartPoleEnv(sensor_model=True)
    generator = np.random.default_rng(0)
    estimator = PendulumStateEstimator()
    max_relative_difference = 0.0
    compared_steps = 0
    for episode in range(2):
        env.reset(seed=episode)
        firmware.pendulum_state_estimator_reset(ctypes.byref(estimator))
        # The first sample of an episode is the reset reading.
        cart_counts, pole_counts = _counts(env, env.state())
        state = firmware.pendulum_state_estimator_update(
            ctypes.byref(estimator), cart_counts, pole_counts
        )
        reference = _measured_values(env.measured_state())
        assert np.allclose(_c_values(state), reference, rtol=ESTIMATOR_RELATIVE_TOLERANCE, atol=0.0)
        assert state.cart_velocity_meters_per_second == 0.0
        assert state.pole_angular_velocity_radians_per_second == 0.0
        command = 0.0
        for step in range(ESTIMATOR_STEPS):
            if step % 15 == 0:
                command = float(generator.uniform(-0.6, 0.6))
            _, _, terminated, truncated, _ = env.step([command])
            cart_counts, pole_counts = _counts(env, env.state())
            reference = _measured_values(env.measured_state())
            assert cart_counts == round(
                reference[0] / params.SENSOR_CART_POSITION_RESOLUTION_METERS
            )
            state = firmware.pendulum_state_estimator_update(
                ctypes.byref(estimator), cart_counts, pole_counts
            )
            measured = _c_values(state)
            assert np.allclose(
                measured,
                reference,
                rtol=ESTIMATOR_RELATIVE_TOLERANCE,
                atol=ESTIMATOR_ABSOLUTE_TOLERANCE,
            ), (episode, step, measured, reference)
            relative = np.abs(measured - reference) / np.maximum(np.abs(reference), 1e-3)
            max_relative_difference = max(max_relative_difference, float(relative.max()))
            compared_steps += 1
            if terminated or truncated:
                break
    assert compared_steps > 300
    print(f"estimator max relative difference {max_relative_difference:.3e}")


def _record_python_episode(seed: int) -> tuple[list[CartPoleState], list[float], list[bool]]:
    """Measured states, commands and LQR phases of one nominal Python swing-up episode."""
    env = CartPoleEnv()
    controller = LqrSwingUpController()
    env.reset(seed=seed)
    controller.reset()
    states: list[CartPoleState] = []
    commands: list[float] = []
    phases: list[bool] = []
    done = False
    while not done:
        state = env.measured_state()
        command = controller.force_command(state)
        states.append(state)
        commands.append(command)
        phases.append(controller.is_lqr_active)
        _, _, terminated, truncated, _ = env.step([command])
        done = terminated or truncated
    return states, commands, phases


def test_c_lqr_matches_python_on_a_recorded_swing_up(firmware: ctypes.CDLL) -> None:
    states, commands, phases = _record_python_episode(seed=0)
    assert any(phases) and not all(phases)
    controller = LqrControllerState()
    firmware.lqr_controller_reset(ctypes.byref(controller))
    c_commands = []
    c_phases = []
    for state in states:
        c_state = _to_c_state(state)
        c_commands.append(
            firmware.lqr_controller_step(ctypes.byref(controller), ctypes.byref(c_state))
        )
        c_phases.append(bool(controller.is_lqr_active))
    differences = np.abs(np.array(c_commands) - np.array(commands))
    print(f"lqr max abs command difference {differences.max():.3e} over {len(states)} steps")
    assert differences.max() < COMMAND_TOLERANCE
    assert c_phases == phases


def _random_controller_states(count: int) -> list[CartPoleState]:
    """States over the swing-up, catch and rail guard regions, fixed seed."""
    generator = np.random.default_rng(7)
    limit = params.CART_CENTER_TRAVEL_LIMIT_METERS
    states = []
    for _ in range(count):
        near_upright = generator.random() < 0.4
        spread = 0.8 if near_upright else math.pi
        angle = generator.uniform(-spread, spread)
        states.append(
            CartPoleState(
                cart_position_meters=float(generator.uniform(-limit, limit)),
                pole_angle_radians=float(angle),
                cart_velocity_meters_per_second=float(generator.uniform(-0.7, 0.7)),
                pole_angular_velocity_radians_per_second=float(generator.uniform(-6.0, 6.0)),
            )
        )
    return states


def test_c_lqr_matches_python_on_single_states_over_every_region(firmware: ctypes.CDLL) -> None:
    """Swing-up, catch and rail guard agree for fresh controllers on scattered states."""
    states = _random_controller_states(600)
    # Hanging still, on both sides of the rail middle.
    for position in (-0.1, 0.1):
        states.append(CartPoleState(position, math.pi, 0.0, 0.0))
        states.append(CartPoleState(position, -math.pi + 0.02, 0.0, 0.02))
    guard_commands = 0
    caught = 0
    for state in states:
        python_controller = LqrSwingUpController()
        python_command = python_controller.force_command(state)
        controller = LqrControllerState()
        firmware.lqr_controller_reset(ctypes.byref(controller))
        c_state = _to_c_state(state)
        c_command = firmware.lqr_controller_step(ctypes.byref(controller), ctypes.byref(c_state))
        assert abs(c_command - python_command) < COMMAND_TOLERANCE, state
        assert bool(controller.is_lqr_active) == python_controller.is_lqr_active, state
        assert list(controller.previous_forces_newtons) == pytest.approx(
            list(python_controller._previous_forces_newtons), abs=1e-3
        )
        guard_commands += int(abs(python_command) == 1.0 and not python_controller.is_lqr_active)
        caught += int(python_controller.is_lqr_active)
    assert guard_commands > 0
    assert caught > 0


def test_c_lqr_reset_restores_the_start_state(firmware: ctypes.CDLL) -> None:
    states, _, _ = _record_python_episode(seed=1)
    controller = LqrControllerState()
    firmware.lqr_controller_reset(ctypes.byref(controller))
    first_run = []
    for state in states[:300]:
        c_state = _to_c_state(state)
        first_run.append(firmware.lqr_controller_step(ctypes.byref(controller), ctypes.byref(c_state)))
    firmware.lqr_controller_reset(ctypes.byref(controller))
    assert controller.is_lqr_active == 0
    assert controller.position_integral_meter_seconds == 0.0
    assert list(controller.previous_forces_newtons) == [0.0, 0.0]
    second_run = []
    for state in states[:300]:
        c_state = _to_c_state(state)
        second_run.append(firmware.lqr_controller_step(ctypes.byref(controller), ctypes.byref(c_state)))
    assert first_run == second_run


def _run_closed_loop(
    firmware: ctypes.CDLL, mode: int, seed: int
) -> tuple[CartPoleEnv, str | None, list[float], float]:
    """One nominal episode driven by the C pendulum controller; returns the true angle history."""
    env = CartPoleEnv()
    controller = PendulumController()
    firmware.pendulum_controller_init(ctypes.byref(controller))
    env.reset(seed=seed)
    angles: list[float] = []
    reason = None
    done = False
    max_position = 0.0
    while not done:
        c_state = _to_c_state(env.measured_state())
        command = firmware.pendulum_controller_step(
            ctypes.byref(controller), mode, ctypes.byref(c_state)
        )
        _, _, terminated, truncated, info = env.step([float(command)])
        state = info["state"]
        angles.append(abs(wrap_angle_radians(state.pole_angle_radians)))
        max_position = max(max_position, abs(state.cart_position_meters))
        reason = info["termination_reason"]
        done = terminated or truncated
    return env, reason, angles, max_position


@pytest.mark.parametrize("seed", range(CLOSED_LOOP_EPISODES))
def test_c_lqr_swings_up_and_holds_in_the_simulator(firmware: ctypes.CDLL, seed: int) -> None:
    _, reason, angles, max_position = _run_closed_loop(firmware, MODE_LQR, seed)
    print(f"lqr seed {seed}: end={reason} final={math.degrees(angles[-1]):.2f}deg "
          f"max|x|={max_position:.3f}m")
    # Same rule as lqr.evaluate.EpisodeResult.is_success.
    assert reason == "time_limit"
    assert angles[-1] < SUCCESS_FINAL_ANGLE_RADIANS


@pytest.mark.parametrize("seed", range(CLOSED_LOOP_EPISODES))
def test_c_rl_swings_up_and_holds_in_the_simulator(firmware: ctypes.CDLL, seed: int) -> None:
    _, reason, angles, max_position = _run_closed_loop(firmware, MODE_RL, seed)
    hold_steps = round(RL_HOLD_SECONDS * params.CONTROL_FREQUENCY_HERTZ)
    worst_hold_degrees = math.degrees(max(angles[-hold_steps:]))
    print(f"rl seed {seed}: end={reason} worst angle in last {RL_HOLD_SECONDS:.0f}s="
          f"{worst_hold_degrees:.2f}deg max|x|={max_position:.3f}m")
    assert reason == "time_limit"
    assert max(angles[-hold_steps:]) < RL_UPRIGHT_TOLERANCE_RADIANS


def test_estimator_and_c_lqr_close_the_loop_from_counts(firmware: ctypes.CDLL) -> None:
    env = CartPoleEnv()
    estimator = PendulumStateEstimator()
    controller = PendulumController()
    firmware.pendulum_controller_init(ctypes.byref(controller))
    env.reset(seed=0)
    firmware.pendulum_state_estimator_reset(ctypes.byref(estimator))
    cart_counts, pole_counts = _counts(env, env.state())
    measured = firmware.pendulum_state_estimator_update(
        ctypes.byref(estimator), cart_counts, pole_counts
    )
    done = False
    info = {}
    while not done:
        command = firmware.pendulum_controller_step(
            ctypes.byref(controller), MODE_LQR, ctypes.byref(measured)
        )
        _, _, terminated, truncated, info = env.step([float(command)])
        cart_counts, pole_counts = _counts(env, info["state"])
        measured = firmware.pendulum_state_estimator_update(
            ctypes.byref(estimator), cart_counts, pole_counts
        )
        done = terminated or truncated
    final_angle = abs(wrap_angle_radians(info["state"].pole_angle_radians))
    assert info["termination_reason"] == "time_limit"
    assert final_angle < SUCCESS_FINAL_ANGLE_RADIANS


def _step(firmware: ctypes.CDLL, controller: PendulumController, mode: int, **fields: float) -> float:
    state = PendulumState(
        fields.get("cart_position_meters", 0.0),
        fields.get("cart_velocity_meters_per_second", 0.0),
        fields.get("pole_angle_radians", math.pi),
        fields.get("pole_angular_velocity_radians_per_second", 0.0),
    )
    return firmware.pendulum_controller_step(
        ctypes.byref(controller), mode, ctypes.byref(state)
    )


def test_stop_mode_returns_zero(firmware: ctypes.CDLL) -> None:
    controller = PendulumController()
    firmware.pendulum_controller_init(ctypes.byref(controller))
    for angle in (math.pi, 0.1, -2.0):
        assert _step(firmware, controller, MODE_STOP, pole_angle_radians=angle) == 0.0
    # A running controller does not leak a command into STOP.
    assert _step(firmware, controller, MODE_LQR, pole_angle_radians=0.05) != 0.0
    assert _step(firmware, controller, MODE_STOP, pole_angle_radians=0.05) == 0.0


@pytest.mark.parametrize("mode", [MODE_LQR, MODE_RL])
def test_travel_limit_cuts_the_command(firmware: ctypes.CDLL, mode: int) -> None:
    limit = params.CART_CENTER_TRAVEL_LIMIT_METERS
    controller = PendulumController()
    firmware.pendulum_controller_init(ctypes.byref(controller))
    inside = _step(
        firmware, controller, mode, cart_position_meters=0.9 * limit, pole_angle_radians=0.1
    )
    assert inside != 0.0
    for position in (limit * 1.01, -limit * 1.01, 1.0):
        assert _step(
            firmware, controller, mode, cart_position_meters=position, pole_angle_radians=0.1
        ) == 0.0


@pytest.mark.parametrize("mode", [MODE_LQR, MODE_RL])
def test_travel_cut_stays_latched_until_the_mode_changes(firmware: ctypes.CDLL, mode: int) -> None:
    limit = params.CART_CENTER_TRAVEL_LIMIT_METERS
    controller = PendulumController()
    firmware.pendulum_controller_init(ctypes.byref(controller))
    assert _step(firmware, controller, mode, cart_position_meters=limit * 1.01,
                 pole_angle_radians=0.1) == 0.0
    # Back inside the limit: still cut.
    for _ in range(3):
        assert _step(firmware, controller, mode, cart_position_meters=0.0,
                     pole_angle_radians=0.1) == 0.0
    # Any mode change clears the latch (STOP included).
    _step(firmware, controller, MODE_STOP)
    assert controller.is_travel_cut_latched == 0
    assert _step(firmware, controller, mode, cart_position_meters=0.0,
                 pole_angle_radians=0.1) != 0.0
    other = MODE_RL if mode == MODE_LQR else MODE_LQR
    _step(firmware, controller, mode, cart_position_meters=limit * 1.01, pole_angle_radians=0.1)
    assert controller.is_travel_cut_latched == 1
    _step(firmware, controller, other, cart_position_meters=0.0, pole_angle_radians=0.1)
    assert controller.is_travel_cut_latched == 0


@pytest.mark.parametrize("mode", [MODE_LQR, MODE_RL])
def test_nan_position_gives_zero(firmware: ctypes.CDLL, mode: int) -> None:
    controller = PendulumController()
    firmware.pendulum_controller_init(ctypes.byref(controller))
    assert _step(firmware, controller, mode, cart_position_meters=math.nan,
                 pole_angle_radians=0.1) == 0.0
    # The NaN trips the latch too.
    assert _step(firmware, controller, mode, cart_position_meters=0.0,
                 pole_angle_radians=0.1) == 0.0


def test_non_finite_command_gives_zero(firmware: ctypes.CDLL) -> None:
    controller = PendulumController()
    firmware.pendulum_controller_init(ctypes.byref(controller))
    assert _step(firmware, controller, MODE_LQR, pole_angle_radians=math.nan) == 0.0
    assert _step(firmware, controller, MODE_LQR, pole_angle_radians=math.inf) == 0.0


def test_changing_the_mode_resets_the_newly_selected_controller(firmware: ctypes.CDLL) -> None:
    controller = PendulumController()
    firmware.pendulum_controller_init(ctypes.byref(controller))
    for _ in range(5):
        _step(firmware, controller, MODE_LQR, cart_position_meters=0.1, pole_angle_radians=0.05)
    assert controller.lqr.is_lqr_active == 1
    assert controller.lqr.previous_forces_newtons[0] != 0.0
    _step(firmware, controller, MODE_RL, pole_angle_radians=0.05)
    assert controller.rl.balance_engaged == 1
    _step(firmware, controller, MODE_STOP)
    # Back to LQR: the old queue and phase are gone, the first step is a fresh one.
    first = _step(firmware, controller, MODE_LQR, cart_position_meters=0.1, pole_angle_radians=0.05)
    fresh = PendulumController()
    firmware.pendulum_controller_init(ctypes.byref(fresh))
    expected = _step(firmware, fresh, MODE_LQR, cart_position_meters=0.1, pole_angle_radians=0.05)
    assert first == expected
    _step(firmware, controller, MODE_RL, pole_angle_radians=0.05)
    assert controller.rl.previous_command != 0.0
    _step(firmware, controller, MODE_STOP)
    # Back to RL: the filter starts from zero again, like a fresh controller.
    first_rl = _step(firmware, controller, MODE_RL, pole_angle_radians=0.05)
    expected_rl = _step(firmware, fresh, MODE_RL, pole_angle_radians=0.05)
    assert first_rl == expected_rl
