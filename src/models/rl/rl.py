"""Train a reinforcement learning policy for the cart-pole swing-up.

Run from ``src/models``::

    python -m rl.rl
    python -m rl.rl --algorithm sac --timesteps 500000

Training randomizes the rig physics on every episode; evaluation uses the
nominal physics. The policy observes six values; the last one is its previous
action. Checkpoints, the best policy and the final policy are written to
``<repository>/models/weights``, which git already ignores.
"""

from __future__ import annotations

import argparse
import ctypes
import os
import sys
from pathlib import Path

import torch
from stable_baselines3 import PPO, SAC
from stable_baselines3.common.base_class import BaseAlgorithm
from stable_baselines3.common.callbacks import CheckpointCallback, EvalCallback
from stable_baselines3.common.evaluation import evaluate_policy
from stable_baselines3.common.vec_env import DummyVecEnv, SubprocVecEnv, VecMonitor

from rl.policy_io import load_policy_weights
from rl.wrappers import (
    BalanceWrapper,
    RlCatchWrapper,
    NEAR_UPRIGHT_START_PROBABILITY,
    LqrCatchWrapper,
    ShapedRewardWrapper,
)
from simulation.env import CartPoleEnv

REPOSITORY_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_OUTPUT_DIRECTORY = REPOSITORY_ROOT / "models" / "weights"
DEFAULT_CHECKPOINT_INTERVAL = 50_000
DEFAULT_EVALUATION_INTERVAL = 25_000


def parse_arguments() -> argparse.Namespace:
    """Read the command line options."""
    parser = argparse.ArgumentParser(description="Train a cart-pole swing-up policy.")
    parser.add_argument(
        "--algorithm",
        choices=("ppo", "sac"),
        default="ppo",
        help="learning algorithm (default: ppo)",
    )
    parser.add_argument(
        "--task",
        choices=("plain", "shaped", "hybrid", "balance", "rl_catch"),
        default="plain",
        help=(
            "plain: the environment reward; shaped: upright-only reward and some "
            "near-upright starts; hybrid: the policy swings up, LQR catches; balance: start "
            "near upright, end on a fall, smoothed commands; rl_catch: the policy swings "
            "up, the --balance-policy catches (default: plain)"
        ),
    )
    parser.add_argument(
        "--environment-count",
        type=int,
        default=1,
        help="parallel training environments, one process each (default: 1)",
    )
    parser.add_argument(
        "--timesteps",
        type=int,
        default=200_000,
        help="total environment steps to learn (default: 200000)",
    )
    parser.add_argument(
        "--seed",
        type=int,
        default=0,
        help="random seed, also covers the environment (default: 0)",
    )
    parser.add_argument(
        "--gamma",
        type=float,
        default=0.999,
        help="discount factor; 0.999 is about a five second horizon (default)",
    )
    parser.add_argument(
        "--device",
        default="cpu",
        help="torch device, cpu or cuda (default: cpu)",
    )
    parser.add_argument(
        "--no-randomize-physics",
        "--no-randomize-friction",
        dest="randomize_physics",
        action="store_false",
        help="train with the nominal physics instead of randomizing it",
    )
    parser.add_argument(
        "--eval-episodes",
        type=int,
        default=5,
        help="episodes per evaluation (default: 5)",
    )
    parser.add_argument(
        "--initial-policy",
        type=Path,
        default=None,
        help="start from the weights of a saved policy instead of from scratch",
    )
    parser.add_argument(
        "--balance-policy",
        type=Path,
        default=None,
        help="saved balance policy that catches the pole for --task rl_catch",
    )
    parser.add_argument(
        "--evaluate-randomized",
        action="store_true",
        help="pick the best policy on randomized physics instead of the nominal rig",
    )
    parser.add_argument(
        "--torch-threads",
        type=int,
        default=4,
        help="CPU threads for the network updates (default: 4)",
    )
    parser.add_argument(
        "--low-priority",
        action="store_true",
        help="run below normal priority so the computer stays responsive",
    )
    parser.add_argument(
        "--output-directory",
        type=Path,
        default=DEFAULT_OUTPUT_DIRECTORY,
        help="where checkpoints and policies are written",
    )
    return parser.parse_args()


def lower_process_priority() -> None:
    """Drop this process (and the environment workers it starts) below normal."""
    if sys.platform == "win32":
        below_normal_priority_class = 0x4000
        kernel = ctypes.windll.kernel32
        kernel.SetPriorityClass(kernel.GetCurrentProcess(), below_normal_priority_class)
    else:
        os.nice(10)


def make_environment(
    randomize_physics: bool,
    environment_count: int = 1,
    task: str = "plain",
    training: bool = True,
    balance_policy_path: Path | None = None,
) -> VecMonitor:
    """Build a monitored vectorized environment; more than one runs in subprocesses."""

    def create_environment():
        environment = CartPoleEnv(randomize_physics=randomize_physics)
        if task == "shaped":
            # Evaluation always starts hanging; only training gets near-upright starts.
            probability = NEAR_UPRIGHT_START_PROBABILITY if training else 0.0
            return ShapedRewardWrapper(environment, probability)
        if task == "hybrid":
            return LqrCatchWrapper(environment)
        if task == "balance":
            return BalanceWrapper(environment)
        if task == "rl_catch":
            return RlCatchWrapper(environment, str(balance_policy_path))
        return environment

    factories = [create_environment] * environment_count
    if environment_count == 1:
        return VecMonitor(DummyVecEnv(factories))
    return VecMonitor(SubprocVecEnv(factories))


def build_model(
    algorithm: str,
    environment: VecMonitor,
    seed: int,
    gamma: float,
    device: str,
) -> BaseAlgorithm:
    """Create the algorithm with sensible defaults for this task."""
    if algorithm == "ppo":
        return PPO(
            "MlpPolicy",
            environment,
            seed=seed,
            gamma=gamma,
            device=device,
            n_steps=4096,
            batch_size=512,
            # Decaying step size and a KL stop keep late training from undoing
            # what the policy learned (earlier runs collapsed after ~4M steps).
            learning_rate=lambda remaining_progress: 3e-4 * remaining_progress,
            target_kl=0.02,
            verbose=1,
        )
    return SAC(
        "MlpPolicy",
        environment,
        seed=seed,
        gamma=gamma,
        device=device,
        buffer_size=300_000,
        batch_size=256,
        learning_rate=3e-4,
        learning_starts=1_000,
        verbose=1,
    )


def build_callbacks(
    algorithm: str,
    output_directory: Path,
    evaluation_environment: VecMonitor,
    evaluation_episodes: int,
    environment_count: int = 1,
) -> list[CheckpointCallback | EvalCallback]:
    """Save checkpoints and evaluate the policy while it trains."""
    checkpoint_directory = output_directory / "checkpoints"
    evaluation_directory = output_directory / "evaluations"
    checkpoint_directory.mkdir(parents=True, exist_ok=True)
    evaluation_directory.mkdir(parents=True, exist_ok=True)

    checkpoint_callback = CheckpointCallback(
        save_freq=max(DEFAULT_CHECKPOINT_INTERVAL // environment_count, 1),
        save_path=str(checkpoint_directory),
        name_prefix=algorithm,
    )
    evaluation_callback = EvalCallback(
        evaluation_environment,
        best_model_save_path=str(evaluation_directory),
        log_path=str(evaluation_directory),
        eval_freq=max(DEFAULT_EVALUATION_INTERVAL // environment_count, 1),
        n_eval_episodes=evaluation_episodes,
        deterministic=True,
        verbose=1,
    )
    return [checkpoint_callback, evaluation_callback]


def main() -> None:
    """Train, evaluate and save one policy."""
    arguments = parse_arguments()
    arguments.output_directory.mkdir(parents=True, exist_ok=True)

    if arguments.low_priority:
        lower_process_priority()
    # A tiny network trains faster with few torch threads.
    torch.set_num_threads(arguments.torch_threads)

    if arguments.task == "rl_catch" and arguments.balance_policy is None:
        raise SystemExit("--task rl_catch needs --balance-policy")
    training_environment = make_environment(
        arguments.randomize_physics,
        arguments.environment_count,
        arguments.task,
        balance_policy_path=arguments.balance_policy,
    )
    evaluation_environment = make_environment(
        randomize_physics=arguments.evaluate_randomized,
        task=arguments.task,
        training=False,
        balance_policy_path=arguments.balance_policy,
    )

    print(
        f"task={arguments.task}  algorithm={arguments.algorithm}  timesteps={arguments.timesteps}  "
        f"gamma={arguments.gamma}  device={arguments.device}  "
        f"randomize_physics={arguments.randomize_physics}"
    )

    model = build_model(
        algorithm=arguments.algorithm,
        environment=training_environment,
        seed=arguments.seed,
        gamma=arguments.gamma,
        device=arguments.device,
    )
    if arguments.initial_policy is not None:
        load_policy_weights(model, arguments.initial_policy)
        print(f"initial policy: {arguments.initial_policy}")
    model.learn(
        total_timesteps=arguments.timesteps,
        callback=build_callbacks(
            algorithm=arguments.algorithm,
            output_directory=arguments.output_directory,
            evaluation_environment=evaluation_environment,
            evaluation_episodes=arguments.eval_episodes,
            environment_count=arguments.environment_count,
        ),
    )

    policy_path = arguments.output_directory / f"{arguments.algorithm}_final"
    model.save(policy_path)
    mean_reward, standard_deviation = evaluate_policy(
        model,
        evaluation_environment,
        n_eval_episodes=arguments.eval_episodes,
        deterministic=True,
    )
    print(
        f"final evaluation: {mean_reward:.2f} +/- {standard_deviation:.2f} "
        f"over {arguments.eval_episodes} episodes"
    )
    print(f"saved policy: {policy_path}.zip")

    training_environment.close()
    evaluation_environment.close()


if __name__ == "__main__":
    main()
