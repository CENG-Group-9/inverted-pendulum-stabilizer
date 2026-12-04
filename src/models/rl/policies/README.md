# Trained RL policies

Two PPO policies (Stable-Baselines3 zip files, default `MlpPolicy`) trained on the
hardware model in `src/models/simulation` with randomized physics (50 cm 40 g rod, no
tip disk). Together they swing the pole up from hanging and hold it upright; no LQR is
involved.

| File | Job | Trained with |
|---|---|---|
| `balance_ppo.zip` | Holds the pole upright | `--task balance --algorithm ppo --initial-policy <previous balance_ppo.zip> --timesteps 3000000` (best evaluation checkpoint, after 125k steps; later checkpoints evaluated worse) |
| `swingup_ppo.zip` | Swings the pole up and hands it to the balance policy | `--task rl_catch --balance-policy balance_ppo.zip --initial-policy <previous swingup_ppo.zip> --timesteps 6000000` (best evaluation checkpoint, after 5.5M steps) |

## Running them

Observation (6 values, from the measured state): cart position / travel limit,
cos(angle), sin(angle), cart velocity (m/s), pole angular velocity (rad/s), previous
command. Action: normalized force command in [-1, 1] times `MAX_FORCE_NEWTONS`.

Each control period (200 Hz):

All angles and velocities below are the measured ones.

1. If the balance policy is not in charge and |angle| < 0.15 rad and
   |angular velocity| < 2.0 rad/s, hand over to it and start its filter from the
   previous command.
2. If the balance policy is in charge and |angle| > 0.52 rad, hand back to swing-up.
3. Swing-up in charge: command = swing-up action.
   Balance in charge: command = 0.5 * previous command + 0.5 * balance action.

Load with `rl.policy_io.load_policy_weights` (`PPO.load` fails on newer torch); the
rule above is `rl.wrappers.RlCatchWrapper`.

## Results in simulation (4 December 2026)

Watch or re-run them from `src/models`:

    python -m rl.evaluate --task rl_catch --model-path rl/policies/swingup_ppo.zip         --balance-policy rl/policies/balance_ppo.zip --episodes 20 [--randomize-physics] [--render]

Success means the pole is within 10 deg of upright for the last 5 s of a 15 s episode.
Swing-up from hanging + balance, randomized physics, seeds 0-159:

| Controller | Success | Reached upright | Track limit hits |
|---|---|---|---|
| These RL policies | 86/160 | 114/160 | 10 |
| Previous RL policies (trained for the old rod with the tip disk) | 54/160 | 156/160 | 70 |
| LQR (`lqr/lqr.py`) | 135/160 | 146/160 | 0 |

With nominal physics the RL policies hold the pole in 2/2 episodes, upright after 3.7 s.
The final checkpoints of both trainings did worse than the best evaluation checkpoints
(at most 88/160 and 0/2 nominal), so the best evaluation checkpoints are kept.

## On the ESP32

`python -m rl.export_header` writes both actors and the hand-over rule to
`rl/rl_policy.h` (float32, about 9,300 weights). `src/firmware/control` calls its
`rl_controller_step` in RL mode.
