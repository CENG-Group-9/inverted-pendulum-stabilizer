# Trained RL policies

Two PPO policies (Stable-Baselines3 zip files, default `MlpPolicy`) trained on the
hardware model in `src/models/simulation` with randomized physics. Together they swing
the pole up from hanging and hold it upright; no LQR is involved.

| File | Job | Trained with |
|---|---|---|
| `balance_ppo.zip` | Holds the pole upright | `--task balance --algorithm ppo --timesteps 3000000` |
| `swingup_ppo.zip` | Swings the pole up and hands it to the balance policy | `--task rl_catch --balance-policy balance_ppo.zip --initial-policy <shaped v2 best> --timesteps 6000000` (best evaluation checkpoint) |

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

## Results in simulation (1 December 2026)

Watch or re-run them from `src/models`:

    python -m rl.evaluate --task rl_catch --model-path rl/policies/swingup_ppo.zip         --balance-policy rl/policies/balance_ppo.zip --episodes 20 [--randomize-physics] [--render]


Success means the pole is within 10 deg of upright for the last 5 s of a 15 s episode.

| Test | Nominal physics | Randomized physics |
|---|---|---|
| Balance from +-5 deg | 20/20 | 40/40 |
| Balance from +-10 deg | 0/20 (track limit) | 6/40 |
| Swing-up from hanging + balance | 20/20, upright after 4.6 s | 26/40 |

Both policies were trained with pivot dry friction drawn from 0.001-0.008 N m. Most
randomized failures above come from the top of that range: a stiff pivot lets the pole
stick a few degrees off upright. `simulation/params.py` now draws 0.001-0.005 N m, an
estimate from the parts (KFL08 contact seals, E6B2 encoder at most 0.98 mN m), not a
measurement. With that range (randomized physics, seeds as listed):

| Swing-up from hanging + balance | Seeds 0-159 | Seeds 240-559 |
|---|---|---|
| These RL policies | 136/160 | 265/320 |
| LQR (`lqr/lqr.py`) | 124/160 | not run |

Retraining the swing-up policy on the narrower range (two seeds, 6M steps each) did not
beat these policies, so they stay.

## On the ESP32

`python -m rl.export_header` writes both actors and the hand-over rule to
`rl/rl_policy.h` (float32, about 9,300 weights). `src/firmware/control` calls its
`rl_controller_step` in RL mode.
