# Models

Simulation, LQR and RL for the inverted pendulum. The control loop runs on the
ESP32-S3; this module trains controllers offline, evaluates them in MuJoCo and
exports them as C headers. Python 3.10, SI units. Run every command from
`src/models`.

## Requirements

```bash
conda env create -f environment.yml
conda activate inverted-pendulum
```

`environment.yml` provides `numpy`, `scipy`, `pytest`, `gymnasium`,
`stable-baselines3`, `mujoco` and `torch`. `mujoco` brings `glfw` for the viewer,
which also needs an OpenGL display.

## Run

```bash
python -m demo            # 1 STOP, 2 LQR, 3 RL, R reset, U upright, Space pause
python -m simulation.view # plain environment
python -m lqr.evaluate    # LQR episodes, --render to watch
python -m rl.evaluate --task rl_catch \
    --model-path rl/policies/swingup_ppo.zip \
    --balance-policy rl/policies/balance_ppo.zip
```

Export the controllers and rig constants to the firmware headers:

```bash
python -m lqr.export_header      # lqr/lqr_gains.h
python -m lqr.export_rig_header  # lqr/rig_constants.h
python -m rl.export_header       # rl/rl_policy.h
```

## Layout

| Path | Content |
|---|---|
| `simulation/` | `params.py` (physical values), `env.py` (`CartPoleEnv`, MuJoCo, 200 Hz, sensors), `view.py` |
| `lqr/` | LQR design and swing-up, evaluation, header export |
| `rl/` | PPO/SAC training (`rl.py`, `wrappers.py`), TD3 training (`train_td3.py`, `td3_env.py`), evaluation, export |
| `rl/policies/` | trained policy archives, see `rl/policies/README.md` |
| `demo.py` | STOP / LQR / RL demo in the MuJoCo viewer |
| `tests/` | environment, wrapper, export and demo tests |

## Data types

`simulation/params.py` is the source for the physical values; the environment,
the LQR design and the RL pipelines read them. The main quantities and their
types:

| Quantity | Type | Unit |
|---|---|---|
| masses: `cart`, `hub`, `tip_disk`, `drive_reflected` | `float` | kg |
| forces: `motor_stall`, `cart_dry` | `float` | N |
| speeds: `motor_no_load` | `float` | m/s |
| lengths: `rod`, `tip_height`, `center_of_mass` | `float` | m |
| angles and noise: `encoder_zero_offset`, `extra_angle_noise` | `float` | rad |
| inertias: `about_pivot`, `about_center_of_mass` | `float` | kg·m² |
| friction: `cart_viscous`, `pole_viscous`, `pole_dry` | `float` | N·s/m, N·m·s/rad, N·m |
| `latency_control_periods` | `int` | control periods |
| `dead_zone_duty` | `float` | 0–1 |

The environment uses and returns:

| Value | Type |
|---|---|
| `state()` | `CartPoleState`, four `float` fields: m, rad, m/s, rad/s |
| observation | `np.ndarray`, shape `(6,)`, `float32` |
| action | `np.ndarray`, shape `(1,)`, `float32`, in [-1, 1] |
| reward | `float` |

The exported C headers use 32-bit `float` for weights and constants, and `int`
for sizes and the balance flag.

The observation is `[cart position / travel limit, cos(angle), sin(angle), cart
velocity, pole angular velocity, previous command]`.

## Training

Two pipelines:

| Pipeline | Entry point | Policies |
|---|---|---|
| PPO/SAC | `python -m rl.rl` | `balance_ppo`, `swingup_ppo`, runs in `models/weights/` |
| TD3 | `python -m rl.train_td3` | `td3_400000`, `td3_425000` |

The last training was TD3 and used only `rl/train_td3.py`, `rl/td3_env.py`,
`simulation/env.py` and `simulation/params.py`:

```bash
python -m rl.train_td3 --steps 300000 --output-directory ../../models/weights/td3
```

It writes `training_config.json`, `evaluations.jsonl`, `checkpoints/`,
`td3_best.zip`, `td3_final.zip` and replay buffers. `td3_400000` resumed at
350,000 steps (seed 0, learning rate 3e-4); `td3_425000` resumed at 400,000
toward 450,000 (seed 20261205, learning rate 1e-4, action-noise sigma 0.1). The
script defaults are 3e-4, 1M buffer and sigma 0.2, so the committed pair came
from different arguments.

The 425k checkpoint records Python 3.13.18, Stable-Baselines3 2.9.2 and PyTorch
2.14.1+cpu; `environment.yml` pins Python 3.10, so behaviour is reproducible,
not bit for bit.

## Policies

| File | Job |
|---|---|
| `balance_ppo.zip` | PPO, holds the pole upright |
| `swingup_ppo.zip` | PPO, swings up and hands over |
| `td3_400000.zip` | TD3, stabilizes a relative target |
| `td3_425000.zip` | TD3, swings up |

`demo.py` uses the TD3 pair. The firmware header `rl_policy.h` is generated from
the PPO pair.

PPO hand-over at 200 Hz: enter balance below 0.15 rad and 2.0 rad/s, leave above
0.52 rad, balance command = 0.5 previous + 0.5 action. Success is within 10 deg
for the last 5 s of a 15 s episode.

| PPO test (1 Dec 2026) | Nominal | Randomized |
|---|---|---|
| Balance from +-5 deg | 20/20 | 40/40 |
| Balance from +-10 deg | 0/20 | 6/40 |
| Swing-up + balance | 20/20 | 26/40 |

## Test

```bash
pytest
```
