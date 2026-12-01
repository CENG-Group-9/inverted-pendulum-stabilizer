"""Interactive simulation interface for the MuJoCo cart-pole environment.

Run from ``src/models``::

    python -m simulation.view
    python -m simulation.view --random-friction
    python -m simulation.view --rl-algorithm sac --model-path ../../models/weights/sac_final.zip

The window opens frozen in the initial state. Use the ``LQR``, ``RL``, and
``STOP`` buttons to start, switch between approaches from the initial state,
or stop and return the rig to the initial state.
"""

from __future__ import annotations

import argparse
import math
import os
import time
import tkinter as tk
from enum import Enum
from pathlib import Path
from typing import Any, Callable, Protocol

# Load PyTorch before MuJoCo/Tkinter OpenGL context initialization to avoid Windows DLL conflicts.
os.environ.setdefault("KMP_DUPLICATE_LIB_OK", "TRUE")
import torch  # noqa: E402, F401
import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from lqr.lqr import LqrSwingUpController
from simulation import params
from simulation.env import CartPoleEnv, CartPoleState, wrap_angle_radians

REPOSITORY_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_WEIGHTS_DIRECTORY = REPOSITORY_ROOT / "models" / "weights"

DEFAULT_CAMERA_AZIMUTH_DEGREES = 90.0
DEFAULT_CAMERA_ELEVATION_DEGREES = -12.0
DEFAULT_CAMERA_DISTANCE_METERS = 1.45
DEFAULT_CAMERA_LOOKAT = (0.0, 0.0, 0.0)

FRAME_INTERVAL_MILLISECONDS = 16
MAX_CONTROL_STEPS_PER_FRAME = 10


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
            return "Frozen"
        if self._active_approach == ControlApproach.LQR:
            return "LQR (Balancing)" if self._lqr_controller.is_lqr_active else "LQR (Swing-Up)"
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


class SimulationWindow:
    """Tkinter simulation window displaying the MuJoCo rig and control buttons."""

    def __init__(self, session: SimulationSession, rl_algorithm: str) -> None:
        self._session = session
        self._rl_algorithm = rl_algorithm
        self._control_period_seconds = 1.0 / params.CONTROL_FREQUENCY_HERTZ
        self._accumulated_seconds = 0.0
        self._last_tick_time = time.perf_counter()
        self._after_identifier: str | None = None
        self._drag_origin: tuple[int, int] | None = None
        self._photo_image: tk.PhotoImage | None = None

        model = self._session.environment.model
        render_width = min(640, int(model.vis.global_.offwidth))
        render_height = min(480, int(model.vis.global_.offheight))
        self._renderer = mujoco.Renderer(
            model, height=render_height, width=render_width
        )
        self._camera = self._create_default_camera()

        self._root = tk.Tk()
        self._root.title("Inverted Pendulum Simulation - Module 1")
        self._root.resizable(False, False)
        self._root.configure(bg="#1e222a")
        self._root.protocol("WM_DELETE_WINDOW", self._on_close)

        self._build_ui(render_width, render_height)
        self._refresh_button_styles()
        self._render_frame()
        self._update_telemetry()

    @staticmethod
    def _create_default_camera() -> mujoco.MjvCamera:
        """Create a front-angled camera framing the full track and pole."""
        camera = mujoco.MjvCamera()
        mujoco.mjv_defaultCamera(camera)
        camera.azimuth = DEFAULT_CAMERA_AZIMUTH_DEGREES
        camera.elevation = DEFAULT_CAMERA_ELEVATION_DEGREES
        camera.distance = DEFAULT_CAMERA_DISTANCE_METERS
        camera.lookat[:] = DEFAULT_CAMERA_LOOKAT
        return camera

    def _build_ui(self, render_width: int, render_height: int) -> None:
        """Construct the control buttons, 3D viewport, and telemetry readout."""
        controls_frame = tk.Frame(self._root, bg="#1e222a", padx=12, pady=10)
        controls_frame.pack(fill=tk.X)

        button_font = ("Segoe UI", 11, "bold")
        self._lqr_button = tk.Button(
            controls_frame,
            text="LQR",
            width=12,
            font=button_font,
            relief=tk.FLAT,
            cursor="hand2",
            command=self._on_lqr_clicked,
        )
        self._lqr_button.pack(side=tk.LEFT, padx=(0, 8))

        self._rl_button = tk.Button(
            controls_frame,
            text="RL",
            width=12,
            font=button_font,
            relief=tk.FLAT,
            cursor="hand2",
            command=self._on_rl_clicked,
        )
        self._rl_button.pack(side=tk.LEFT, padx=(0, 8))

        self._stop_button = tk.Button(
            controls_frame,
            text="STOP",
            width=12,
            font=button_font,
            relief=tk.FLAT,
            cursor="hand2",
            bg="#b93838",
            fg="#ffffff",
            activebackground="#d14949",
            activeforeground="#ffffff",
            command=self._on_stop_clicked,
        )
        self._stop_button.pack(side=tk.LEFT)

        self._status_label = tk.Label(
            controls_frame,
            text="",
            font=("Segoe UI", 10, "bold"),
            bg="#1e222a",
            fg="#e5e9f0",
            anchor="e",
        )
        self._status_label.pack(side=tk.RIGHT, fill=tk.X, expand=True)

        viewport_frame = tk.Frame(
            self._root, bg="#0f1115", bd=1, relief=tk.SUNKEN
        )
        viewport_frame.pack(padx=12, pady=(0, 8))

        self._viewport_label = tk.Label(
            viewport_frame,
            width=render_width,
            height=render_height,
            bg="#0f1115",
        )
        self._viewport_label.pack()
        self._viewport_label.bind("<ButtonPress-1>", self._on_mouse_press)
        self._viewport_label.bind("<B1-Motion>", self._on_mouse_drag)
        self._viewport_label.bind("<ButtonRelease-1>", self._on_mouse_release)
        self._viewport_label.bind("<Double-Button-1>", self._on_reset_camera)
        self._viewport_label.bind("<MouseWheel>", self._on_mouse_wheel)

        footer_frame = tk.Frame(self._root, bg="#1e222a", padx=12, pady=8)
        footer_frame.pack(fill=tk.X)

        self._telemetry_label = tk.Label(
            footer_frame,
            text="",
            font=("Consolas", 10),
            bg="#1e222a",
            fg="#c8d0dc",
            anchor="w",
        )
        self._telemetry_label.pack(fill=tk.X)

        self._message_label = tk.Label(
            footer_frame,
            text="Drag viewport to orbit, scroll to zoom, double-click to reset view.",
            font=("Segoe UI", 9),
            bg="#1e222a",
            fg="#8c96a8",
            anchor="w",
        )
        self._message_label.pack(fill=tk.X, pady=(4, 0))

    def _set_message(self, message: str, is_error: bool = False) -> None:
        """Display an informational or error message in the footer."""
        color = "#ff7b7b" if is_error else "#8c96a8"
        self._message_label.configure(text=message, fg=color)

    def _on_lqr_clicked(self) -> None:
        """Start or switch to LQR control from the initial state."""
        self._session.select_approach(ControlApproach.LQR)
        self._accumulated_seconds = 0.0
        self._last_tick_time = time.perf_counter()
        self._set_message("Running LQR swing-up and stabilization from initial state.")
        self._refresh_button_styles()
        self._render_frame()
        self._update_telemetry()

    def _on_rl_clicked(self) -> None:
        """Start or switch to RL control from the initial state."""
        try:
            self._session.select_approach(ControlApproach.RL)
        except RlPolicyNotFoundError as error:
            self._session.stop()
            self._refresh_button_styles()
            self._render_frame()
            self._update_telemetry()
            self._set_message(str(error), is_error=True)
            print(error)
            return

        self._accumulated_seconds = 0.0
        self._last_tick_time = time.perf_counter()
        self._set_message(
            f"Running RL ({self._rl_algorithm.upper()}) policy from initial state."
        )
        self._refresh_button_styles()
        self._render_frame()
        self._update_telemetry()

    def _on_stop_clicked(self) -> None:
        """Stop simulation and return the system to the frozen initial state."""
        self._session.stop()
        self._accumulated_seconds = 0.0
        self._set_message("Stopped and reset to frozen initial state.")
        self._refresh_button_styles()
        self._render_frame()
        self._update_telemetry()

    def _on_mouse_press(self, event: tk.Event[tk.Misc]) -> None:
        self._drag_origin = (event.x, event.y)

    def _on_mouse_drag(self, event: tk.Event[tk.Misc]) -> None:
        if self._drag_origin is None:
            return
        delta_x = event.x - self._drag_origin[0]
        delta_y = event.y - self._drag_origin[1]
        self._drag_origin = (event.x, event.y)

        self._camera.azimuth -= delta_x * 0.35
        self._camera.elevation = max(
            -89.0, min(89.0, self._camera.elevation - delta_y * 0.35)
        )
        if not self._session.is_running:
            self._render_frame()

    def _on_mouse_release(self, _event: tk.Event[tk.Misc]) -> None:
        self._drag_origin = None

    def _on_reset_camera(self, _event: tk.Event[tk.Misc]) -> None:
        self._camera = self._create_default_camera()
        if not self._session.is_running:
            self._render_frame()

    def _on_mouse_wheel(self, event: tk.Event[tk.Misc]) -> None:
        zoom_factor = 0.9 if event.delta > 0 else 1.1
        self._camera.distance = max(
            0.4, min(5.0, float(self._camera.distance) * zoom_factor)
        )
        if not self._session.is_running:
            self._render_frame()

    def _refresh_button_styles(self) -> None:
        """Highlight the active control approach and update status text."""
        active = self._session.active_approach
        lqr_active = self._session.is_running and active == ControlApproach.LQR
        rl_active = self._session.is_running and active == ControlApproach.RL

        self._lqr_button.configure(
            bg="#2e8b57" if lqr_active else "#343b48",
            fg="#ffffff",
            activebackground="#3aa368" if lqr_active else "#454e5e",
            activeforeground="#ffffff",
        )
        self._rl_button.configure(
            bg="#2b6cb0" if rl_active else "#343b48",
            fg="#ffffff",
            activebackground="#3582d4" if rl_active else "#454e5e",
            activeforeground="#ffffff",
        )

        if not self._session.is_running:
            self._status_label.configure(
                text="State: FROZEN (Initial State)", fg="#f0c674"
            )
        else:
            self._status_label.configure(
                text=f"State: ACTIVE  |  {self._session.phase_label}",
                fg="#8fd89e",
            )

    def _render_frame(self) -> None:
        """Render the current MuJoCo scene into the Tkinter viewport."""
        self._renderer.update_scene(
            self._session.environment.data, camera=self._camera
        )
        pixels = self._renderer.render()
        ppm_header = f"P6 {pixels.shape[1]} {pixels.shape[0]} 255\n".encode("ascii")
        self._photo_image = tk.PhotoImage(
            data=ppm_header + pixels.tobytes(), format="PPM"
        )
        self._viewport_label.configure(image=self._photo_image)

    def _update_telemetry(self) -> None:
        """Update the live state readout label."""
        state = self._session.state
        angle_degrees = math.degrees(wrap_angle_radians(state.pole_angle_radians))
        self._telemetry_label.configure(
            text=(
                f"x={state.cart_position_meters:+.3f} m   "
                f"angle={angle_degrees:+6.1f} deg   "
                f"x_dot={state.cart_velocity_meters_per_second:+.2f} m/s   "
                f"angle_dot={state.pole_angular_velocity_radians_per_second:+.2f} rad/s"
            )
        )

    def _on_tick(self) -> None:
        """Step physics in real time when active and redraw the viewport."""
        now = time.perf_counter()
        elapsed_seconds = min(now - self._last_tick_time, 0.1)
        self._last_tick_time = now

        if self._session.is_running:
            self._accumulated_seconds += elapsed_seconds
            steps_executed = 0
            while (
                self._accumulated_seconds >= self._control_period_seconds
                and steps_executed < MAX_CONTROL_STEPS_PER_FRAME
            ):
                termination_reason = self._session.step_once()
                self._accumulated_seconds -= self._control_period_seconds
                steps_executed += 1
                if termination_reason is not None:
                    self._set_message(
                        f"Episode ended ({termination_reason}); restarted from initial state."
                    )

            self._render_frame()
            self._refresh_button_styles()
            self._update_telemetry()

        self._after_identifier = self._root.after(
            FRAME_INTERVAL_MILLISECONDS, self._on_tick
        )

    def _on_close(self) -> None:
        """Release MuJoCo rendering resources and exit the event loop."""
        if self._after_identifier is not None:
            self._root.after_cancel(self._after_identifier)
            self._after_identifier = None
        self._renderer.close()
        self._root.destroy()

    def run(self) -> None:
        """Start the Tkinter event loop until the user closes the window."""
        self._last_tick_time = time.perf_counter()
        self._after_identifier = self._root.after(
            FRAME_INTERVAL_MILLISECONDS, self._on_tick
        )
        self._root.mainloop()


def parse_arguments() -> argparse.Namespace:
    """Parse CLI options for the simulation interface."""
    parser = argparse.ArgumentParser(
        description="Interactive MuJoCo cart-pole simulation interface."
    )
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
    """Open the simulation interface in a frozen initial state."""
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
    window = SimulationWindow(session=session, rl_algorithm=arguments.rl_algorithm)
    window.run()


if __name__ == "__main__":
    main()
