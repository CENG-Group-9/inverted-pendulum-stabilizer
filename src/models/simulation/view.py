"""Interactive MuJoCo viewer for the cart-pole simulation.

Run from ``src/models``::

    python -m simulation.view
    python -m simulation.view --random-friction
    python -m simulation.view --rl-algorithm ppo --model-path ../../models/weights/ppo_final.zip

The viewer opens frozen in the initial state.

Keys:
    1: start or switch to LQR (resets to initial state when switching)
    2: start or switch to RL (resets to initial state when switching)
    Space: STOP (freeze and return to initial state)
"""

from __future__ import annotations

import argparse
import math
import os
import queue
import time
from enum import Enum
from pathlib import Path
from typing import Any, Callable, Protocol

# Load PyTorch before MuJoCo OpenGL initialization to avoid Windows DLL conflicts.
os.environ.setdefault("KMP_DUPLICATE_LIB_OK", "TRUE")
import torch  # noqa: E402, F401
import mujoco  # noqa: E402
import mujoco.viewer  # noqa: E402
import numpy as np  # noqa: E402

from lqr.lqr import LqrSwingUpController  # noqa: E402
from simulation import params  # noqa: E402
from simulation.env import CartPoleEnv, CartPoleState, wrap_angle_radians  # noqa: E402

REPOSITORY_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_WEIGHTS_DIRECTORY = REPOSITORY_ROOT / "models" / "weights"

KEY_1 = 49
KEY_2 = 50
KEY_SPACE = 32

STATUS_INTERVAL_SECONDS = 0.5


class ControlApproach(str, Enum):
    """Selectable stabilization approaches in the simulation interface."""

    LQR = "LQR"
    RL = "RL"


class RlPolicy(Protocol):
    """Minimal policy interface compatible with Stable-Baselines3 models."""

    def predict(
        self, observation: np.ndarray, deterministic: bool = True
    ) -> tuple[np.ndarray, Any]:
        """Return an action array and optional recurrent state."""


class RlPolicyNotFoundError(FileNotFoundError):
    """Raised when the requested RL weights file does not exist."""


def default_rl_model_path(algorithm: str) -> Path:
    """Return the default saved policy path for an RL algorithm."""
    return DEFAULT_WEIGHTS_DIRECTORY / f"{algorithm}_final.zip"


def load_rl_policy(algorithm: str, model_path: Path | None = None) -> RlPolicy:
    """Load a trained Stable-Baselines3 policy from disk.

    Args:
        algorithm: Training algorithm name (``"ppo"`` or ``"sac"``).
        model_path: Optional explicit path to the saved ``.zip`` weights file.

    Returns:
        The loaded policy ready for deterministic inference.

    Raises:
        ValueError: If ``algorithm`` is not ``"ppo"`` or ``"sac"``.
        RlPolicyNotFoundError: If the policy file does not exist.
    """
    if algorithm not in ("ppo", "sac"):
        raise ValueError(f"unsupported RL algorithm: {algorithm}")

    resolved_path = (
        default_rl_model_path(algorithm) if model_path is None else model_path
    )
    if not resolved_path.exists():
        raise RlPolicyNotFoundError(
            f"RL weights not found at '{resolved_path}'. "
            f"Train with 'python -m rl.rl --algorithm {algorithm}' or pass --model-path."
        )

    from stable_baselines3 import PPO, SAC

    algorithm_class = PPO if algorithm == "ppo" else SAC
    return algorithm_class.load(resolved_path, device="cpu")


class SimulationSession:
    """State machine coordinating the environment, LQR controller, and RL policy."""

    def __init__(
        self,
        environment: CartPoleEnv,
        lqr_controller: LqrSwingUpController | None = None,
        rl_policy_loader: Callable[[], RlPolicy] | None = None,
        seed: int = 0,
        start_upright: bool = False,
    ) -> None:
        self._environment = environment
        self._lqr_controller = (
            LqrSwingUpController() if lqr_controller is None else lqr_controller
        )
        self._rl_policy_loader = rl_policy_loader
        self._rl_policy: RlPolicy | None = None
        self._seed = seed
        self._start_upright = start_upright

        self._active_approach: ControlApproach | None = None
        self._is_running = False
        self._step_count = 0

        startup_options = (
            {"pole_angle_radians": params.POLE_ANGLE_UPRIGHT_RADIANS}
            if start_upright
            else None
        )
        self._latest_observation, _ = self._environment.reset(
            seed=self._seed, options=startup_options
        )
        captured_initial_state = self._environment.state()
        self._initial_options = {
            "pole_angle_radians": captured_initial_state.pole_angle_radians,
            "cart_position_meters": captured_initial_state.cart_position_meters,
        }
        self._initial_state = captured_initial_state
        self._lqr_controller.reset()

    @property
    def environment(self) -> CartPoleEnv:
        """Underlying MuJoCo cart-pole environment."""
        return self._environment

    @property
    def is_running(self) -> bool:
        """Whether simulation stepping is currently active."""
        return self._is_running

    @property
    def active_approach(self) -> ControlApproach | None:
        """Currently active approach, or ``None`` when frozen."""
        return self._active_approach

    @property
    def initial_state(self) -> CartPoleState:
        """Captured initial physical state used for every reset."""
        return self._initial_state

    @property
    def state(self) -> CartPoleState:
        """Current physical state of the cart-pole system."""
        return self._environment.state()

    @property
    def step_count(self) -> int:
        """Number of control steps elapsed since the last reset."""
        return self._step_count

    @property
    def phase_label(self) -> str:
        """Human-readable label describing the active controller phase."""
        if not self._is_running or self._active_approach is None:
            return "Frozen (Initial State)"
        if self._active_approach == ControlApproach.LQR:
            return (
                "LQR (Balancing)"
                if self._lqr_controller.is_lqr_active
                else "LQR (Swing-Up)"
            )
        return "RL"

    def reset_to_initial_state(self) -> None:
        """Reset the rig and controllers back to the initial state."""
        self._latest_observation, _ = self._environment.reset(
            options=self._initial_options
        )
        self._lqr_controller.reset()
        self._step_count = 0

    def select_approach(self, approach: ControlApproach) -> None:
        """Select LQR or RL and start from the initial state.

        If the selected approach is already active and running, this is a no-op.
        If the other approach is active, the rig is brought back to its initial
        state before starting with the newly selected approach.
        """
        if self._is_running and self._active_approach == approach:
            return

        if approach == ControlApproach.RL and self._rl_policy is None:
            if self._rl_policy_loader is None:
                raise RuntimeError("no RL policy loader was configured")
            self._rl_policy = self._rl_policy_loader()

        self.reset_to_initial_state()
        self._active_approach = approach
        self._is_running = True

    def stop(self) -> None:
        """Freeze the simulation and return the system to its initial state."""
        self._is_running = False
        self._active_approach = None
        self.reset_to_initial_state()

    def step_once(self) -> str | None:
        """Advance one control step when active.

        Returns:
            Termination reason string if the episode ended and reset, else ``None``.
        """
        if not self._is_running or self._active_approach is None:
            return None

        if self._active_approach == ControlApproach.LQR:
            force_command = self._lqr_controller.force_command(
                self._environment.state()
            )
            action: np.ndarray | list[float] = [force_command]
        else:
            assert self._rl_policy is not None
            action, _ = self._rl_policy.predict(
                self._latest_observation, deterministic=True
            )

        self._latest_observation, _, terminated, truncated, info = (
            self._environment.step(action)
        )
        self._step_count += 1

        if terminated or truncated:
            termination_reason = info["termination_reason"]
            self.reset_to_initial_state()
            return termination_reason
        return None


class ViewerCommandQueue:
    """Translates MuJoCo viewer key presses into thread-safe session commands."""

    def __init__(self) -> None:
        self._commands: queue.Queue[str] = queue.Queue()

    def on_key(self, keycode: int) -> None:
        """Handle one key press from the MuJoCo viewer."""
        if keycode == KEY_1:
            self._commands.put("LQR")
        elif keycode == KEY_2:
            self._commands.put("RL")
        elif keycode == KEY_SPACE:
            self._commands.put("STOP")

    def drain(self) -> list[str]:
        """Return all queued commands in arrival order."""
        pending: list[str] = []
        while True:
            try:
                pending.append(self._commands.get_nowait())
            except queue.Empty:
                return pending


def apply_viewer_commands(
    session: SimulationSession,
    command_queue: ViewerCommandQueue,
    rl_algorithm: str,
) -> str | None:
    """Apply any queued key commands to ``session`` and return status message."""
    last_message: str | None = None
    for command in command_queue.drain():
        if command == "LQR":
            session.select_approach(ControlApproach.LQR)
            last_message = "Started LQR from initial state."
            print(last_message)
        elif command == "RL":
            try:
                session.select_approach(ControlApproach.RL)
                last_message = f"Started RL ({rl_algorithm.upper()}) from initial state."
                print(last_message)
            except RlPolicyNotFoundError as error:
                session.stop()
                last_message = str(error)
                print(last_message)
        elif command == "STOP":
            session.stop()
            last_message = "Stopped and reset to frozen initial state."
            print(last_message)
    return last_message


def update_viewer_overlay(
    viewer: mujoco.viewer.Handle,
    session: SimulationSession,
    status_message: str,
) -> None:
    """Display the current controller state, key hints, and telemetry on the viewer."""
    state = session.state
    angle_degrees = math.degrees(wrap_angle_radians(state.pole_angle_radians))
    viewer.set_texts(
        [
            (
                mujoco.mjtFontScale.mjFONTSCALE_150,
                mujoco.mjtGridPos.mjGRID_TOPLEFT,
                "Mode\nControls\nStatus\nPosition / Angle",
                (
                    f"{session.phase_label}\n"
                    "[1] LQR   [2] RL   [Space] STOP\n"
                    f"{status_message}\n"
                    f"x={state.cart_position_meters:+.3f} m   "
                    f"angle={angle_degrees:+6.1f} deg"
                ),
            )
        ]
    )


def print_status(session: SimulationSession) -> None:
    """Print one line with the current state."""
    state = session.state
    angle_degrees = math.degrees(wrap_angle_radians(state.pole_angle_radians))
    print(
        f"[{session.phase_label}] "
        f"x={state.cart_position_meters:+.3f} m  "
        f"angle={angle_degrees:+6.1f} deg  "
        f"x_dot={state.cart_velocity_meters_per_second:+.2f} m/s  "
        f"angle_dot={state.pole_angular_velocity_radians_per_second:+.2f} rad/s"
    )


def parse_arguments() -> argparse.Namespace:
    """Parse CLI options for the simulation viewer."""
    parser = argparse.ArgumentParser(description="Watch the cart-pole simulation.")
    parser.add_argument(
        "--random-friction",
        action="store_true",
        help="draw a new friction configuration on every reset",
    )
    parser.add_argument(
        "--seed",
        type=int,
        default=0,
        help="random seed for the initial state (default: 0)",
    )
    parser.add_argument(
        "--rl-algorithm",
        choices=("ppo", "sac"),
        default="sac",
        help="algorithm used when loading default RL weights (default: sac)",
    )
    parser.add_argument(
        "--model-path",
        type=Path,
        default=None,
        help="explicit path to a saved RL policy zip file",
    )
    return parser.parse_args()


def main() -> None:
    """Open the MuJoCo viewer frozen in the initial state."""
    arguments = parse_arguments()
    environment = CartPoleEnv(randomize_friction=arguments.random_friction)
    session = SimulationSession(
        environment=environment,
        lqr_controller=LqrSwingUpController(),
        rl_policy_loader=lambda: load_rl_policy(
            algorithm=arguments.rl_algorithm,
            model_path=arguments.model_path,
        ),
        seed=arguments.seed,
    )
    command_queue = ViewerCommandQueue()
    control_period_seconds = 1.0 / params.CONTROL_FREQUENCY_HERTZ
    status_message = "Frozen at initial state. Press 1 (LQR) or 2 (RL) to start."
    print(status_message)

    with mujoco.viewer.launch_passive(
        environment.model,
        environment.data,
        key_callback=command_queue.on_key,
    ) as viewer:
        update_viewer_overlay(viewer, session, status_message)
        viewer.sync()
        next_step_time = time.perf_counter()
        last_status_time = 0.0

        while viewer.is_running():
            with viewer.lock():
                command_message = apply_viewer_commands(
                    session, command_queue, arguments.rl_algorithm
                )
                if command_message is not None:
                    status_message = command_message
                    last_status_time = 0.0

                if session.is_running:
                    termination_reason = session.step_once()
                    if termination_reason is not None:
                        status_message = (
                            f"Episode ended ({termination_reason}); restarted."
                        )
                        print(status_message)

            update_viewer_overlay(viewer, session, status_message)
            viewer.sync()

            now = time.perf_counter()
            if session.is_running and now - last_status_time > STATUS_INTERVAL_SECONDS:
                print_status(session)
                last_status_time = now

            next_step_time += control_period_seconds
            sleep_seconds = next_step_time - time.perf_counter()
            if sleep_seconds > 0.0:
                time.sleep(sleep_seconds)
            else:
                next_step_time = time.perf_counter()


if __name__ == "__main__":
    main()
