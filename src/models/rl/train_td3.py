"""Train one TD3 actor for both swing-up and stabilization (no LQR).

Usage from the repository root:
    PYTHONPATH=src/models python -m rl.train_td3 --steps 1000 --eval-every 0 --checkpoint-every 0 --final-eval-episodes 0 --output-directory /tmp/td3-check

A full pilot can be run with --steps 300000. This script does not silently
change the nominal physics or the TD3 environment.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict
import json
from pathlib import Path
import subprocess

import numpy as np
import torch
from stable_baselines3 import TD3
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.noise import NormalActionNoise
from stable_baselines3.common.vec_env import DummyVecEnv, VecMonitor

from rl.td3_env import TD3CartPoleEnv
from simulation import params


def evaluate(model: TD3, num_episodes: int, seed_offset: int = 50_000) -> dict[str, float]:
    """Evaluate on held-out near-down starts with exploration noise disabled."""
    env = TD3CartPoleEnv(training=False)
    returns, successes, max_positions, catches = [], [], [], []
    try:
        for episode in range(num_episodes):
            observation, _ = env.reset(seed=seed_offset + episode)
            total = 0.0
            for _ in range(round(20 * 100)):
                action, _ = model.predict(observation, deterministic=True)
                observation, reward, terminated, truncated, info = env.step(action)
                total += float(reward)
                if terminated or truncated:
                    returns.append(total)
                    successes.append(float(info['episode_success']))
                    max_positions.append(float(info['max_abs_cart_meters']))
                    if info['swingup_time_seconds'] is not None:
                        catches.append(float(info['swingup_time_seconds']))
                    break
            else:
                raise RuntimeError('TD3 evaluation episode exceeded its 20 s limit')
    finally:
        env.close()

    return {
        'episodes': num_episodes,
        'success_count': int(sum(successes)),
        'success_rate': float(np.mean(successes)),
        'mean_reward': float(np.mean(returns)),
        'mean_max_abs_cart_m': float(np.mean(max_positions)),
        'catch_rate': len(catches) / num_episodes,
        'mean_first_catch_s': float(np.mean(catches)) if catches else None,
    }


class TD3TrainingCallback(BaseCallback):
    def __init__(self, output: Path, eval_every: int, checkpoint_every: int,
                 eval_episodes: int, verbose: int = 0) -> None:
        super().__init__(verbose=verbose)
        self.output = output
        self.eval_every = eval_every
        self.checkpoint_every = checkpoint_every
        self.eval_episodes = eval_episodes
        self.best_score = (-1.0, float('-inf'))
        history = output / 'evaluations.jsonl'
        if history.exists():
            for line in history.read_text(encoding='utf-8').splitlines():
                if line.strip():
                    past = json.loads(line)
                    self.best_score = max(
                        self.best_score,
                        (float(past['success_rate']), float(past['mean_reward'])),
                    )

    def _on_training_start(self) -> None:
        self.training_env.env_method('set_training_step', self.num_timesteps)

    def _on_step(self) -> bool:
        # Curriculum changes only initial-state mixture; no mid-episode resets.
        if self.num_timesteps % 1000 == 0:
            self.training_env.env_method('set_training_step', self.num_timesteps)
        if self.checkpoint_every and self.num_timesteps % self.checkpoint_every == 0:
            base = self.output / 'checkpoints' / f'td3_{self.num_timesteps}'
            self.model.save(str(base))
            self.model.save_replay_buffer(str(base) + '_replay.pkl')
            print(f'Checkpoint saved at {self.num_timesteps:,} steps', flush=True)
        if self.eval_every and self.num_timesteps % self.eval_every == 0:
            result = evaluate(self.model, self.eval_episodes)
            result['timestep'] = self.num_timesteps
            with (self.output / 'evaluations.jsonl').open('a', encoding='utf-8') as f:
                f.write(json.dumps(result, sort_keys=True) + '\n')
            score = (result['success_rate'], result['mean_reward'])
            if score > self.best_score:
                self.best_score = score
                self.model.save(str(self.output / 'td3_best'))
            print('Evaluation:', json.dumps(result, sort_keys=True), flush=True)
        return True


def arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description='One-policy TD3 cart-pole training')
    parser.add_argument('--steps', type=int, default=300_000,
                        help='Number of ADDITIONAL training steps (default: 300000)')
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--device', choices=['cpu', 'cuda', 'auto'], default='cpu')
    parser.add_argument('--torch-threads', type=int, default=2)
    parser.add_argument('--output-directory', type=Path, required=True)
    parser.add_argument('--eval-every', type=int, default=100_000)
    parser.add_argument('--eval-episodes', type=int, default=10)
    parser.add_argument('--checkpoint-every', type=int, default=100_000)
    parser.add_argument('--final-eval-episodes', type=int, default=40)
    parser.add_argument('--resume-model', type=Path, default=None)
    parser.add_argument('--resume-buffer', type=Path, default=None)
    args = parser.parse_args()
    if args.steps < 1 or args.eval_every < 0 or args.checkpoint_every < 0:
        parser.error('steps must be positive; intervals must be nonnegative')
    if args.eval_every and args.eval_episodes < 1:
        parser.error('--eval-episodes must be >= 1 when evaluation is enabled')
    if args.final_eval_episodes < 0 or (args.resume_buffer and not args.resume_model):
        parser.error('Invalid final evaluation episodes or resume arguments')
    return args


def main() -> None:
    args = arguments()
    torch.set_num_threads(args.torch_threads)
    args.output_directory.mkdir(parents=True, exist_ok=True)
    (args.output_directory / 'checkpoints').mkdir(exist_ok=True)
    try:
        git_commit = subprocess.check_output(
            ['git', 'rev-parse', '--short', 'HEAD'], text=True,
            stderr=subprocess.DEVNULL,
            cwd=Path(__file__).resolve().parents[3],
        ).strip()
    except Exception:
        git_commit = 'unknown'

    config = {
        'algorithm': 'TD3', 'single_actor': True, 'lqr': False,
        'nominal_physics': asdict(params.NOMINAL_PHYSICS),
        'cart_mass_kg': params.CART_MASS_KILOGRAMS,
        'pole_mass_kg': params.POLE_ASSEMBLY.mass_kilograms,
        'pole_length_m': params.POLE_ROD_LENGTH_METERS,
        'travel_limit_m': params.CART_CENTER_TRAVEL_LIMIT_METERS,
        'git_commit': git_commit,
        'training_arguments': {k: str(v) if isinstance(v, Path) else v
                               for k, v in vars(args).items()},
    }
    with (args.output_directory / 'training_config.json').open('w', encoding='utf-8') as f:
        json.dump(config, f, indent=2, sort_keys=True)

    env = VecMonitor(DummyVecEnv([lambda: TD3CartPoleEnv(training=True)]))
    try:
        if args.resume_model:
            model = TD3.load(str(args.resume_model), env=env, device=args.device)
            if args.resume_buffer:
                model.load_replay_buffer(str(args.resume_buffer))
            # Restore exploration explicitly, even across SB3 version changes.
            model.action_noise = NormalActionNoise(
                mean=np.zeros(1), sigma=0.2 * np.ones(1)
            )
            print(f'Resumed at {model.num_timesteps:,} timesteps', flush=True)
        else:
            model = TD3(
                'MlpPolicy', env, seed=args.seed, device=args.device,
                learning_rate=3e-4, buffer_size=1_000_000, learning_starts=10_000,
                batch_size=256, gamma=0.999, tau=0.005,
                train_freq=(1, 'step'), gradient_steps=1, policy_delay=2,
                target_policy_noise=0.2, target_noise_clip=0.5,
                action_noise=NormalActionNoise(mean=np.zeros(1), sigma=0.2 * np.ones(1)),
                policy_kwargs={'net_arch': [256, 256]}, verbose=1,
            )

        callback = TD3TrainingCallback(args.output_directory, args.eval_every,
                                       args.checkpoint_every, args.eval_episodes)
        print('TD3 training starts:', args.steps, 'additional steps', flush=True)
        model.learn(total_timesteps=args.steps, callback=callback,
                    reset_num_timesteps=not bool(args.resume_model))
        model.save(str(args.output_directory / 'td3_final'))
        model.save_replay_buffer(str(args.output_directory / 'td3_final_replay.pkl'))
        print('Final model + replay buffer saved.', flush=True)
        if args.final_eval_episodes:
            final = evaluate(model, args.final_eval_episodes, seed_offset=70_000)
            (args.output_directory / 'final_evaluation.json').write_text(
                json.dumps(final, indent=2, sort_keys=True), encoding='utf-8')
            print('Final evaluation:', json.dumps(final, sort_keys=True), flush=True)
    finally:
        env.close()


if __name__ == '__main__':
    main()
