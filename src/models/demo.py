"""Presentation demo: one MuJoCo window, three controllers, manual cart jogs.

Run from ``src/models``::

    python -m demo
    python -m demo --randomize-physics --seed 3

Keys:
    1: STOP (command 0)
    2: LQR swing-up and balance
    3: RL (swing-up policy, then balance policy)
    Left / Right arrow: jog the cart (short full motor command, overrides the controller)
    R: reset with the pole hanging
    U: reset near upright
    Space: pause or resume

When the cart reaches the track end the screen says so, waits one second and
restarts hanging in the same mode. The RL mode needs torch and stable-baselines3.
"""

from __future__ import annotations

import argparse
import math
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Protocol

import numpy as np

from lqr.lqr import LqrSwingUpController
from lqr.simulation_config import SIMULATION_LQR_CONFIG
from rl.wrappers import (
    ACTION_SMOOTHING_PREVIOUS_WEIGHT,
    BALANCE_FALL_ANGLE_RADIANS,
    RL_CATCH_ENTER_ANGLE_RADIANS,
    RL_CATCH_ENTER_ANGULAR_SPEED_RADIANS_PER_SECOND,
)
from rl.td3_demo_controller import Td3DemoController
from simulation import params
from simulation.env import CartPoleEnv, wrap_angle_radians

KEY_1 = 49
KEY_2 = 50
KEY_3 = 51
KEY_LEFT_ARROW = 263
KEY_RIGHT_ARROW = 262
KEY_A = 65
KEY_C = 67
KEY_D = 68
KEY_J = 74
KEY_L = 76
KEY_SPACE = 32
KEY_R = 82
KEY_U = 85

MODE_STOP = "STOP"
MODE_LQR = "LQR"
MODE_RL = "RL"
MODE_KEYS = {KEY_1: MODE_STOP, KEY_2: MODE_LQR, KEY_3: MODE_RL}

POLICY_DIRECTORY = Path(__file__).resolve().parent / "rl" / "policies"
SWING_UP_POLICY_PATH = POLICY_DIRECTORY / "swingup_ppo.zip"
BALANCE_POLICY_PATH = POLICY_DIRECTORY / "balance_ppo.zip"

# A jog drives the cart motor by hand for a short time, overriding the controller,
# like the manual left/right buttons on the rig.
JOG_DURATION_SECONDS = 0.1  # about 15 cm of travel with the motor off; balancing recovers
JOG_COMMAND = 1.0
TARGET_STEP_METERS = 0.05
TARGET_LIMIT_METERS = min(0.15, params.CART_CENTER_TRAVEL_LIMIT_METERS - 0.05)
POLE_PUSH_FORCE_NEWTONS = 1.0
POLE_PUSH_DURATION_SECONDS = 0.10
# The observation stores the command as float32; larger gaps mean a jog replaced it.
JOG_DETECT_TOLERANCE = 1e-4
UPRIGHT_START_ANGLE_RADIANS = 0.02
END_PAUSE_SECONDS = 1.0
STATUS_INTERVAL_SECONDS = 0.5
OVERLAY_INTERVAL_SECONDS = 0.05

HELP_LEFT = (
    "1 STOP\n2 LQR\n3 RL\nLeft/Right target (LQR/RL)\n"
    "C center target\nA/D push pole (not RL)\nJ/L jog motor\n"
    "R reset hanging\nU reset upright\nSpace pause"
)


class Controller(Protocol):
    """What the demo needs from a controller."""

    def reset(self) -> None: ...

    def command(self, env: CartPoleEnv) -> float: ...

    @property
    def phase(self) -> str: ...


class StopController:
    """Always commands zero."""

    phase = "motor off"

    def reset(self) -> None:
        pass

    def command(self, env: CartPoleEnv) -> float:
        return 0.0


class LqrController:
    """Energy swing-up and LQR balance from ``lqr.lqr``."""

    def __init__(self) -> None:
        self._controller = LqrSwingUpController(config=SIMULATION_LQR_CONFIG)

    @property
    def phase(self) -> str:
        return "balancing" if self._controller.is_lqr_active else "swing-up"

    def reset(self) -> None:
        self._controller.reset()

    def command(self, env: CartPoleEnv, target_cart_position_meters: float = 0.0) -> float:
        return self._controller.force_command(
            env.measured_state(), target_cart_position_meters
        )


class RlController:
    """Swing-up policy plus balance policy, with the ``RlCatchWrapper`` rule.

    Each control period, from the measured state: hand over to the balance
    policy near upright (its filter starts from the previous command), hand back
    when the pole leans past the fall angle. Balance in charge: command is the
    filtered balance action; otherwise the swing-up action. Both policies see
    the environment's own observation, previous-command slot included.
    """

    def __init__(
        self,
        swing_up_policy_path: Path = SWING_UP_POLICY_PATH,
        balance_policy_path: Path = BALANCE_POLICY_PATH,
    ) -> None:
        # Imported here so --help and the tests without torch still work.
        import torch
        from stable_baselines3 import PPO

        from rl.policy_io import load_policy_weights
        from rl.wrappers import BalanceWrapper

        torch.set_num_threads(1)
        self._swing_up_policy = load_policy_weights(
            PPO("MlpPolicy", BalanceWrapper(CartPoleEnv()), device="cpu"), swing_up_policy_path
        )
        self._balance_policy = load_policy_weights(
            PPO("MlpPolicy", BalanceWrapper(CartPoleEnv()), device="cpu"), balance_policy_path
        )
        self.reset()

    @property
    def phase(self) -> str:
        return "balance policy" if self.engaged else "swing-up policy"

    def reset(self) -> None:
        self.engaged = False
        self._smoothed_command = 0.0

    def command(self, env: CartPoleEnv) -> float:
        # The env's own observation: its last slot is the command it stored.
        observation = env._observation()
        measured_state = env.measured_state()
        pole_angle_radians = abs(wrap_angle_radians(measured_state.pole_angle_radians))
        angular_speed = abs(measured_state.pole_angular_velocity_radians_per_second)
        if (
            not self.engaged
            and pole_angle_radians < RL_CATCH_ENTER_ANGLE_RADIANS
            and angular_speed < RL_CATCH_ENTER_ANGULAR_SPEED_RADIANS_PER_SECOND
        ):
            self.engaged = True
            self._smoothed_command = float(observation[-1])
        elif self.engaged and pole_angle_radians > BALANCE_FALL_ANGLE_RADIANS:
            self.engaged = False
        if self.engaged:
            # A manual jog replaced the last command: restart the filter from what the motor got.
            if abs(float(observation[-1]) - self._smoothed_command) > JOG_DETECT_TOLERANCE:
                self._smoothed_command = float(observation[-1])
            balance_action, _ = self._balance_policy.predict(observation, deterministic=True)
            balance_command = float(np.clip(balance_action[0], -1, 1))
            self._smoothed_command = (
                ACTION_SMOOTHING_PREVIOUS_WEIGHT * self._smoothed_command
                + (1.0 - ACTION_SMOOTHING_PREVIOUS_WEIGHT) * balance_command
            )
            return self._smoothed_command
        swing_up_action, _ = self._swing_up_policy.predict(observation, deterministic=True)
        return float(np.clip(swing_up_action[0], -1, 1))


@dataclass
class StepReport:
    """What one demo step did, for the overlay and the console."""

    terminated: bool
    termination_reason: str | None
    command: float


class DemoSession:
    """The demo logic without any viewer: environment, modes, jogs, restarts."""

    def __init__(
        self,
        env: CartPoleEnv,
        controllers: dict[str, Controller],
        mode: str = MODE_STOP,
        seed: int | None = None,
        jog_command: float = JOG_COMMAND,
    ) -> None:
        self.env = env
        self.controllers = controllers
        self.mode = mode
        self.jog_command = jog_command
        self.steps = 0
        self.end_reason: str | None = None
        self._end_steps_remaining = 0
        self._jog_direction = 0
        self._jog_steps_remaining = 0
        self._steps_per_jog = round(JOG_DURATION_SECONDS * params.CONTROL_FREQUENCY_HERTZ)
        self._pole_body_id = env.model.body("pole").id
        self.target_cart_position_meters = 0.0
        self._pole_push_direction = 0
        self._pole_push_steps_remaining = 0
        self._pole_push_steps = max(
            1, round(POLE_PUSH_DURATION_SECONDS * params.CONTROL_FREQUENCY_HERTZ)
        )
        self._last_pole_push_force_newtons = 0.0
        self._end_pause_steps = round(END_PAUSE_SECONDS * params.CONTROL_FREQUENCY_HERTZ)
        self.reset(upright=False, seed=seed)

    @property
    def controller(self) -> Controller:
        return self.controllers[self.mode]

    @property
    def time_seconds(self) -> float:
        return self.steps / params.CONTROL_FREQUENCY_HERTZ

    def set_mode(self, mode: str) -> bool:
        """Switch controller and reset it; False when the mode is not available."""
        if mode not in self.controllers:
            return False
        self.mode = mode
        self.controller.reset()
        return True

    def reset(self, upright: bool, seed: int | None = None) -> None:
        """Start a new episode, hanging or near upright, keeping the mode."""
        options = (
            {
                "pole_angle_radians": UPRIGHT_START_ANGLE_RADIANS,
                "cart_position_meters": 0.0,
            }
            if upright
            else None
        )
        self.env.reset(seed=seed, options=options)
        self.controller.reset()
        self.steps = 0
        self.end_reason = None
        self._end_steps_remaining = 0
        self._jog_steps_remaining = 0
        self._pole_push_steps_remaining = 0
        self._last_pole_push_force_newtons = 0.0
        self.env.data.xfrc_applied[self._pole_body_id, :] = 0.0

    def change_target(self, direction: int) -> None:
        self.target_cart_position_meters = float(np.clip(
            self.target_cart_position_meters + direction * TARGET_STEP_METERS,
            -TARGET_LIMIT_METERS, TARGET_LIMIT_METERS,
        ))

    def center_target(self) -> None:
        self.target_cart_position_meters = 0.0

    def push_pole(self, direction: int) -> None:
        self._pole_push_direction = direction
        self._pole_push_steps_remaining = self._pole_push_steps
        self._pole_push_visual_until = time.perf_counter() + 0.8

    def jog(self, direction: int) -> None:
        """Drive the cart motor by hand for a moment; direction is +1 (right) or -1."""
        self._jog_direction = direction
        self._jog_steps_remaining = self._steps_per_jog

    def step(self) -> StepReport:
        """Advance one control period; restart after the end pause."""
        if self.end_reason is not None:
            self.env.data.xfrc_applied[self._pole_body_id, :] = 0.0
            self._last_pole_push_force_newtons = 0.0
            self._end_steps_remaining -= 1
            if self._end_steps_remaining <= 0:
                self.reset(upright=False)
            return StepReport(True, self.end_reason, 0.0)

        if isinstance(self.controller, (LqrController, Td3DemoController)):
            command = self.controller.command(
                self.env, target_cart_position_meters=self.target_cart_position_meters
            )
        else:
            command = self.controller.command(self.env)
        if self._jog_steps_remaining > 0:
            command = self._jog_direction * self.jog_command
            self._jog_steps_remaining -= 1

        push_force = 0.0
        if self._pole_push_steps_remaining > 0:
            push_force = self._pole_push_direction * POLE_PUSH_FORCE_NEWTONS
            self._pole_push_steps_remaining -= 1

        self.env.data.xfrc_applied[self._pole_body_id, :] = 0.0
        self.env.data.xfrc_applied[self._pole_body_id, 0] = push_force
        self._last_pole_push_force_newtons = push_force

        _, _, terminated, _, info = self.env.step([command])
        if isinstance(self.controller, Td3DemoController) and not terminated:
            rl_reason = self.controller.termination_reason(self.env)
            if rl_reason is not None:
                terminated = True
                info = dict(info, termination_reason=rl_reason)
        self.steps += 1
        # The 15 s episode time limit is ignored: the demo runs until it fails.
        if terminated:
            self.end_reason = info["termination_reason"]
            self._end_steps_remaining = self._end_pause_steps
        return StepReport(terminated, info["termination_reason"], command)

    def overlay_lines(self) -> tuple[str, str]:
        """Left and right text columns for the on-screen status."""
        state = self.env.state()
        angle_degrees = math.degrees(wrap_angle_radians(state.pole_angle_radians))
        labels = [
            "Mode", "Phase", "Pole angle", "Cart position",
            "Target", "Pole push", "Time",
        ]
        phase = self.controller.phase
        values = [
            self.mode,
            phase,
            f"{angle_degrees:+.1f} deg",
            f"{state.cart_position_meters:+.3f} m",
            f"{self.target_cart_position_meters:+.3f} m",
            f"{self._last_pole_push_force_newtons:+.1f} N",
            f"{self.time_seconds:.1f} s",
        ]
        if self.end_reason is not None:
            reason = "TRACK LIMIT" if self.end_reason == "track_limit" else self.end_reason
            labels.append("Episode")
            values.append(f"{reason}, restarting")
        return "\n".join(labels), "\n".join(values)

    def console_status(self) -> str:
        """One status line, the fallback when the overlay is not available."""
        left, right = self.overlay_lines()
        return "  ".join(f"{a}={b}" for a, b in zip(left.split("\n"), right.split("\n")))


class DemoControls:
    """Turns key presses into requests that the main loop applies."""

    def __init__(self) -> None:
        self.paused = False
        self.requested_mode: str | None = None
        self.requested_jog = 0
        self.requested_target_direction = 0
        self.requested_target_center = False
        self.requested_pole_push = 0
        self.requested_reset: str | None = None

    def on_key(self, keycode: int) -> None:
        """Handle one key press from the viewer."""
        if keycode in MODE_KEYS:
            self.requested_mode = MODE_KEYS[keycode]
        elif keycode == KEY_RIGHT_ARROW:
            self.requested_target_direction = 1
        elif keycode == KEY_LEFT_ARROW:
            self.requested_target_direction = -1
        elif keycode == KEY_C:
            self.requested_target_center = True
        elif keycode == KEY_D:
            self.requested_pole_push = 1
        elif keycode == KEY_A:
            self.requested_pole_push = -1
        elif keycode == KEY_L:
            self.requested_jog = 1
        elif keycode == KEY_J:
            self.requested_jog = -1
        elif keycode == KEY_SPACE:
            self.paused = not self.paused
        elif keycode == KEY_R:
            self.requested_reset = "hanging"
        elif keycode == KEY_U:
            self.requested_reset = "upright"

    def apply(self, session: DemoSession) -> str | None:
        """Hand the pending requests to the session; return a message or None."""
        message = None
        if self.requested_mode is not None:
            mode, self.requested_mode = self.requested_mode, None
            if not session.set_mode(mode):
                message = f"{mode} is not available"
        if self.requested_reset is not None:
            reset, self.requested_reset = self.requested_reset, None
            session.reset(upright=reset == "upright")

        if self.requested_target_direction:
            direction = self.requested_target_direction
            self.requested_target_direction = 0
            session.change_target(direction)

        if self.requested_target_center:
            self.requested_target_center = False
            session.center_target()

        if self.requested_pole_push:
            direction = self.requested_pole_push
            self.requested_pole_push = 0
            if session.mode != MODE_RL:
                session.push_pole(direction)

        if self.requested_jog:
            direction, self.requested_jog = self.requested_jog, 0
            session.jog(direction)
        return message


def build_controllers() -> dict[str, Controller]:
    """STOP and LQR always; RL when torch and the policy files are available."""
    controllers: dict[str, Controller] = {
        MODE_STOP: StopController(),
        MODE_LQR: LqrController(),
    }
    try:
        controllers[MODE_RL] = Td3DemoController()
    except (ImportError, OSError) as error:
        print(f"RL mode disabled: {error}")
    return controllers


def update_overlay(viewer, session: DemoSession, message: str | None) -> bool:
    """Draw the status and the key help; False when the viewer has no overlay."""
    import mujoco

    left, right = session.overlay_lines()
    if message:
        left, right = left + "\nNote", right + f"\n{message}"
    try:
        viewer.set_texts(
            [
                (
                    mujoco.mjtFontScale.mjFONTSCALE_150,
                    mujoco.mjtGridPos.mjGRID_TOPLEFT,
                    left,
                    right,
                ),
                (
                    mujoco.mjtFontScale.mjFONTSCALE_100,
                    mujoco.mjtGridPos.mjGRID_BOTTOMLEFT,
                    HELP_LEFT,
                    "",
                ),
            ]
        )
    except Exception as error:  # noqa: BLE001 - any overlay failure falls back to the console
        print(f"overlay unavailable, using console lines: {error}")
        return False
    return True



# VISUAL_GUIDES_V1: 3D graphics only, physics unchanged.
def draw_visual_guides(viewer, session, mujoco):
    scn = viewer.user_scn
    scn.ngeom = 0
    eye = np.eye(3).reshape(-1)

    def sphere(pos, rgba, radius=0.013):
        if scn.ngeom >= scn.maxgeom:
            return
        geom = scn.geoms[scn.ngeom]
        mujoco.mjv_initGeom(
            geom, mujoco.mjtGeom.mjGEOM_SPHERE,
            [radius, 0, 0], pos, eye, rgba
        )
        scn.ngeom += 1

    def connector(start, end, rgba, kind, width):
        if scn.ngeom >= scn.maxgeom:
            return
        geom = scn.geoms[scn.ngeom]
        mujoco.mjv_initGeom(
            geom, kind, [0.005, 0.005, 0.005],
            [0, 0, 0], eye, rgba
        )
        mujoco.mjv_connector(
            geom, kind, width, start, end
        )
        scn.ngeom += 1

    # Display cart position and target in every mode.
    # Target is supplied to both LQR and RL.
    x = float(session.env.state().cart_position_meters)
    target = float(session.target_cart_position_meters)
    lqr_active = session.mode in (MODE_LQR, MODE_RL)

    cyan = [0.08, 0.72, 1.0, 1.0]
    green = (
        [0.10, 0.95, 0.36, 1.0]
        if lqr_active else [0.40, 0.70, 0.40, 0.65]
    )

    # Blue: actual cart position.
    sphere([x, -0.15, 0.15], cyan, 0.017)

    # Green: requested target position.
    sphere([target, -0.20, 0.15], green, 0.020)

    connector(
        [x, -0.15, -0.025],
        [x, -0.15, 0.15],
        cyan, mujoco.mjtGeom.mjGEOM_LINE, 3.0
    )

    connector(
        [target, -0.20, -0.025],
        [target, -0.20, 0.15],
        green, mujoco.mjtGeom.mjGEOM_LINE, 4.0
    )

    # Arrow from actual cart position toward target.
    if lqr_active and abs(target - x) > 0.015:
        connector(
            [x, -0.18, 0.075],
            [target, -0.18, 0.075],
            green, mujoco.mjtGeom.mjGEOM_ARROW, 0.009
        )

    # Orange force arrow, displayed for 0.8 seconds.
    if time.perf_counter() < getattr(
        session, "_pole_push_visual_until", 0.0
    ):
        # TIP_ARROW_FIX_V1: visualization near tip; force is still at COM.
        pivot = session.env.data.xpos[session._pole_body_id]
        tip_id = session.env.model.geom("pole_tip_disk").id
        tip = session.env.data.geom_xpos[tip_id]
        marker = pivot + 0.85 * (tip - pivot)
        start = [float(marker[0]), float(marker[1]) - 0.09, float(marker[2])]
        end = [
            start[0] + session._pole_push_direction * 0.16,
            start[1],
            start[2]
        ]

        connector(
            start, end, [1.0, 0.30, 0.10, 1.0],
            mujoco.mjtGeom.mjGEOM_ARROW, 0.012
        )


def main() -> None:
    """Open the viewer and run the demo until the window closes."""
    parser = argparse.ArgumentParser(
        description="Presentation demo: switch STOP / LQR / RL live and jog the cart.",
        epilog=(
            "Keys: 1 STOP, 2 LQR, 3 RL, Left/Right target, C center, "
            "A/D push pole (not RL), J/L jog motor, "
            "R reset hanging, U reset near upright, Space pause."
        ),
    )
    parser.add_argument(
        "--randomize-physics",
        action="store_true",
        help="draw a new rig (masses, friction, motor, latency, sensors) on every reset",
    )
    parser.add_argument("--seed", type=int, default=None, help="seed of the first reset")
    arguments = parser.parse_args()

    import mujoco.viewer

    env = CartPoleEnv(randomize_physics=arguments.randomize_physics)
    session = DemoSession(env, build_controllers(), seed=arguments.seed)
    controls = DemoControls()
    control_period_seconds = 1.0 / params.CONTROL_FREQUENCY_HERTZ
    print(HELP_LEFT.replace("\n", " | "))

    with mujoco.viewer.launch_passive(
        env.model, env.data, key_callback=controls.on_key
    ) as viewer:
        next_step_time = time.perf_counter()
        last_status_time = 0.0
        last_overlay_time = 0.0
        overlay_works = True
        message = None
        message_until = 0.0

        while viewer.is_running():
            with viewer.lock():
                text = controls.apply(session)
                if text is not None:
                    message, message_until = text, time.perf_counter() + 2.0
                if not controls.paused:
                    session.step()
                draw_visual_guides(viewer, session, mujoco)
            viewer.sync()
            # Undo MuJoCo's built-in A/D visualization toggles.
            with viewer.lock():
                viewer.opt.flags[mujoco.mjtVisFlag.mjVIS_AUTOCONNECT] = 0
                viewer.opt.flags[mujoco.mjtVisFlag.mjVIS_STATIC] = 1

            now = time.perf_counter()
            if now > message_until:
                message = None
            if overlay_works and now - last_overlay_time >= OVERLAY_INTERVAL_SECONDS:
                overlay_works = update_overlay(viewer, session, message)
                last_overlay_time = now
            if not overlay_works and now - last_status_time > STATUS_INTERVAL_SECONDS:
                print(session.console_status())
                last_status_time = now

            next_step_time += control_period_seconds
            time.sleep(max(0.0, next_step_time - time.perf_counter()))


if __name__ == "__main__":
    main()
