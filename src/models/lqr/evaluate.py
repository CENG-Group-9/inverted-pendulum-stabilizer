"""Evaluate the LQR balance and swing-up controller on the MuJoCo cart-pole env.

Based on Ahmet Burak's lqr-burak evaluator. The controller reads the sensor
model (``env.measured_state()``), as the hardware would.

Run from ``src/models``::

    python -m lqr.evaluate                          # ten swing-up episodes
    python -m lqr.evaluate --balance-only           # start tilted, no swing-up
    python -m lqr.evaluate --episodes 40 --randomize-physics
    python -m lqr.evaluate --randomize-friction     # alias of --randomize-physics
    python -m lqr.evaluate --render                 # watch it in the viewer
    python -m lqr.evaluate --print-gains            # gains in physical units
"""

from __future__ import annotations

import argparse
import math
import time
from collections import Counter
from dataclasses import dataclass

import numpy as np

from lqr.lqr import LqrSwingUpController, physical_gain_table
from lqr.simulation_config import SIMULATION_LQR_CONFIG
from simulation import params
from simulation.env import CartPoleEnv, wrap_angle_radians

SUCCESS_FINAL_ANGLE_RADIANS = math.radians(3.0)
BALANCE_FALL_ANGLE_RADIANS = math.radians(30.0)


@dataclass(frozen=True)
class EpisodeResult:
    """Metrics collected from one evaluation episode."""

    episode_return: float
    length: int
    upright_fraction: float
    swing_up_time_seconds: float | None
    max_cart_position_meters: float
    final_angle_radians: float
    termination_reason: str | None

    @property
    def is_success(self) -> bool:
        """Survived the whole episode and ended upright within three degrees."""
        return (
            self.termination_reason == "time_limit"
            and abs(self.final_angle_radians) < SUCCESS_FINAL_ANGLE_RADIANS
        )


class LqrEpisodeRunner:
    """Steps the LQR + swing-up controller through one episode."""

    def __init__(
        self,
        environment: CartPoleEnv,
        controller: LqrSwingUpController,
        start_angle_radians: float | None = None,
    ) -> None:
        self._environment = environment
        self._controller = controller
        self._start_angle_radians = start_angle_radians
        self._episode_return = 0.0
        self._steps = 0
        self._upright_steps = 0
        self._swing_up_steps: int | None = None
        self._max_cart_position_meters = 0.0
        self._final_angle_radians = 0.0
        self._termination_reason: str | None = None
        self.done = True

    def reset(self, seed: int | None = None, start_angle_radians: float | None = None) -> None:
        """Start a new episode and reset controller hysteresis."""
        if start_angle_radians is not None:
            self._start_angle_radians = start_angle_radians
        options = (
            None
            if self._start_angle_radians is None
            else {
                "pole_angle_radians": self._start_angle_radians,
                "cart_position_meters": 0.0,
            }
        )
        self._environment.reset(seed=seed, options=options)
        self._controller.reset()
        self._episode_return = 0.0
        self._steps = 0
        self._upright_steps = 0
        self._swing_up_steps = None
        self._max_cart_position_meters = 0.0
        self._final_angle_radians = 0.0
        self._termination_reason = None
        self.done = False

    def step(self) -> None:
        """Advance the controller and simulation by one control step."""
        force_command = self._controller.force_command(self._environment.measured_state())
        _, reward, terminated, truncated, info = self._environment.step([force_command])
        state = info["state"]
        self._episode_return += reward
        self._steps += 1
        self._upright_steps += int(info["is_upright"])
        if info["is_upright"] and self._swing_up_steps is None:
            self._swing_up_steps = self._steps
        self._max_cart_position_meters = max(
            self._max_cart_position_meters, abs(state.cart_position_meters)
        )
        self._final_angle_radians = wrap_angle_radians(state.pole_angle_radians)
        self._termination_reason = info["termination_reason"]
        self.done = terminated or truncated

    def result(self) -> EpisodeResult:
        """Return summary statistics for the finished episode."""
        swing_up_time_seconds = (
            None
            if self._swing_up_steps is None
            else self._swing_up_steps / params.CONTROL_FREQUENCY_HERTZ
        )
        return EpisodeResult(
            episode_return=self._episode_return,
            length=self._steps,
            upright_fraction=self._upright_steps / max(self._steps, 1),
            swing_up_time_seconds=swing_up_time_seconds,
            max_cart_position_meters=self._max_cart_position_meters,
            final_angle_radians=self._final_angle_radians,
            termination_reason=self._termination_reason,
        )


def print_result(episode: int, result: EpisodeResult) -> None:
    """Print one episode's evaluation metrics."""
    swing_up = (
        "   n/a"
        if result.swing_up_time_seconds is None
        else f"{result.swing_up_time_seconds:5.2f}s"
    )
    print(
        f"episode {episode:3d}:  return={result.episode_return:8.2f}  "
        f"upright={result.upright_fraction:5.1%}  swing_up={swing_up}  "
        f"max_x={result.max_cart_position_meters:.3f}m  "
        f"final={math.degrees(result.final_angle_radians):7.2f}deg  "
        f"success={result.is_success}  end={result.termination_reason}"
    )


def print_summary(results: list[EpisodeResult]) -> None:
    """Print success rate, swing-up time, track use and termination reasons."""
    successes = sum(result.is_success for result in results)
    swing_up_times = [
        result.swing_up_time_seconds
        for result in results
        if result.swing_up_time_seconds is not None
    ]
    reasons = Counter(result.termination_reason for result in results)
    print(f"success: {successes}/{len(results)} ({successes / len(results):.1%})")
    if swing_up_times:
        print(
            f"swing-up time: mean={np.mean(swing_up_times):.2f}s  "
            f"max={np.max(swing_up_times):.2f}s  "
            f"reached upright in {len(swing_up_times)}/{len(results)}"
        )
    else:
        print(f"swing-up time: never reached upright in {len(results)} episodes")
    max_positions_meters = [result.max_cart_position_meters for result in results]
    print(
        f"max |x|: mean={np.mean(max_positions_meters):.3f}m  "
        f"worst={np.max(max_positions_meters):.3f}m  "
        f"(limit {params.CART_CENTER_TRAVEL_LIMIT_METERS:.3f}m)"
    )
    print(
        "mean return="
        f"{np.mean([result.episode_return for result in results]):.2f}  mean upright="
        f"{np.mean([result.upright_fraction for result in results]):.1%}"
    )
    print(
        "termination reasons: "
        + ", ".join(f"{reason}={count}" for reason, count in sorted(reasons.items()))
    )


def start_angle_for_episode(
    episode: int, balance_only: bool, start_angle_degrees: float
) -> float | None:
    """Tilt alternates in sign for balance-only runs; swing-up starts hanging."""
    if not balance_only:
        return None
    sign = 1.0 if episode % 2 == 0 else -1.0
    return math.radians(sign * start_angle_degrees)


def run_headless(
    environment: CartPoleEnv,
    controller: LqrSwingUpController,
    episodes: int,
    seed: int,
    balance_only: bool,
    start_angle_degrees: float,
) -> list[EpisodeResult]:
    """Run episodes without rendering and print a summary."""
    runner = LqrEpisodeRunner(environment, controller)
    results: list[EpisodeResult] = []
    for episode in range(episodes):
        start_angle = start_angle_for_episode(episode, balance_only, start_angle_degrees)
        runner.reset(seed=seed + episode, start_angle_radians=start_angle)
        while not runner.done:
            runner.step()
        result = runner.result()
        results.append(result)
        print_result(episode, result)
    print_summary(results)
    return results


def run_viewer(
    environment: CartPoleEnv,
    controller: LqrSwingUpController,
    seed: int,
    balance_only: bool,
    start_angle_degrees: float,
) -> None:
    """Watch the LQR + swing-up controller in the MuJoCo viewer."""
    import mujoco.viewer

    runner = LqrEpisodeRunner(environment, controller)
    runner.reset(
        seed=seed,
        start_angle_radians=start_angle_for_episode(0, balance_only, start_angle_degrees),
    )
    episode = 0
    control_period_seconds = 1.0 / params.CONTROL_FREQUENCY_HERTZ

    with mujoco.viewer.launch_passive(environment.model, environment.data) as viewer:
        next_step_time = time.perf_counter()
        while viewer.is_running():
            if runner.done:
                print_result(episode, runner.result())
                episode += 1
                with viewer.lock():
                    runner.reset(
                        seed=seed + episode,
                        start_angle_radians=start_angle_for_episode(
                            episode, balance_only, start_angle_degrees
                        ),
                    )

            with viewer.lock():
                runner.step()
            viewer.sync()

            next_step_time += control_period_seconds
            time.sleep(max(0.0, next_step_time - time.perf_counter()))


def main() -> None:
    """Parse CLI flags and evaluate the LQR controller."""
    parser = argparse.ArgumentParser(description="Evaluate the LQR + swing-up controller.")
    parser.add_argument(
        "--episodes", type=int, default=10, help="episodes without the viewer (default: 10)"
    )
    parser.add_argument("--seed", type=int, default=0, help="first episode seed (default: 0)")
    parser.add_argument(
        "--randomize-physics",
        "--randomize-friction",
        dest="randomize_physics",
        action="store_true",
        help="draw masses, friction, motor, latency and sensor errors every episode "
        "(--randomize-friction is the old name)",
    )
    parser.add_argument(
        "--balance-only",
        action="store_true",
        help="start tilted near upright (alternating sides) instead of hanging down",
    )
    parser.add_argument(
        "--start-angle-degrees",
        type=float,
        default=5.0,
        help="tilt of a balance-only start (default: 5)",
    )
    parser.add_argument("--render", action="store_true", help="watch it in the MuJoCo viewer")
    parser.add_argument(
        "--print-gains",
        action="store_true",
        help="print the LQR gains in physical units and exit",
    )
    arguments = parser.parse_args()

    if arguments.print_gains:
        for name, value in physical_gain_table(SIMULATION_LQR_CONFIG).items():
            print(f"{name} = {value:.6f}")
        return

    terminate_angle = BALANCE_FALL_ANGLE_RADIANS if arguments.balance_only else None
    environment = CartPoleEnv(
        randomize_physics=arguments.randomize_physics,
        terminate_on_pole_angle_radians=terminate_angle,
    )
    controller = LqrSwingUpController(config=SIMULATION_LQR_CONFIG)
    if arguments.render:
        run_viewer(
            environment,
            controller,
            seed=arguments.seed,
            balance_only=arguments.balance_only,
            start_angle_degrees=arguments.start_angle_degrees,
        )
    else:
        run_headless(
            environment,
            controller,
            episodes=arguments.episodes,
            seed=arguments.seed,
            balance_only=arguments.balance_only,
            start_angle_degrees=arguments.start_angle_degrees,
        )


if __name__ == "__main__":
    main()
