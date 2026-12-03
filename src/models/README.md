# Models: simulation, LQR and RL

The cart-pole simulation of our rig, the LQR controller, the two RL policies and the
tools that turn them into C headers for the ESP32. LQR and RL are separate controllers;
both swing the pole up from hanging and hold it upright.

## Setup

Python 3.10 or newer. Either use conda:

    conda env create -f src/models/environment.yml
    conda activate inverted-pendulum

or a plain virtual environment:

    python -m venv .venv
    .venv/Scripts/activate          # Windows; on Linux/macOS: source .venv/bin/activate
    pip install numpy scipy pytest gymnasium mujoco stable-baselines3

`stable-baselines3` brings `torch`; only the RL commands need them.

**Run every command below from `src/models`:**

    cd src/models

## Presentation demo

    python -m demo

Opens the MuJoCo viewer with the pole hanging, in STOP mode. Switch controllers live:

| Key | Action |
|---|---|
| `1` | STOP: motor off |
| `2` | LQR: energy swing-up, then LQR balance |
| `3` | RL: swing-up policy, then balance policy |
| Left / Right arrow | push the cart (one push per press, in any mode) |
| `R` | reset with the pole hanging |
| `U` | reset near upright (about 1 deg) |
| `Space` | pause / resume |

The text at the top left shows the mode, the controller phase, the pole angle, the
cart position and the time. If the cart hits the end of the track, the demo says so
and resets hanging after a second, in the same mode.

Options: `--randomize-physics` draws a new rig (masses, friction, motor, latency, sensor
errors) on every reset; `--seed N` fixes the first draw.

Other keys belong to the MuJoCo viewer and only change the picture, for example `M`
(centre of mass), `J` (joints), `T` (transparent), `W` (wireframe), `I` (inertia boxes).
`R` and `U` also toggle the viewer's reflection and actuator display.

## LQR

    python -m lqr.evaluate --render                       # watch swing-up and balance
    python -m lqr.evaluate --episodes 20                  # score 20 episodes, no viewer
    python -m lqr.evaluate --episodes 20 --randomize-physics
    python -m lqr.evaluate --balance-only                 # start 5 deg off upright
    python -m lqr.evaluate --print-gains                  # gains in physical units

## RL

The trained policies are in `rl/policies` (see its README for how they were trained
and their results).

    python -m rl.evaluate --task rl_catch --model-path rl/policies/swingup_ppo.zip --balance-policy rl/policies/balance_ppo.zip --render
    python -m rl.evaluate --task rl_catch --model-path rl/policies/swingup_ppo.zip --balance-policy rl/policies/balance_ppo.zip --episodes 20 --randomize-physics

Training (hours on a CPU; writes to `--output-directory`):

    python -m rl.rl --task balance --timesteps 3000000 --environment-count 8 --output-directory runs/balance
    python -m rl.rl --task rl_catch --balance-policy rl/policies/balance_ppo.zip --timesteps 6000000 --environment-count 8 --output-directory runs/swingup

Load a saved policy with `rl.policy_io.load_policy_weights`; `PPO.load` fails on newer
torch versions.

## What the scores mean

An episode lasts 15 s and starts with the pole hanging (or tilted, for balance tests).
It ends early if the cart reaches the end of the track.

- `lqr.evaluate` prints `success: N/M`. Success: the episode ran the full 15 s and the
  pole ended within 3 deg of upright.
- `rl.evaluate` prints the share of time the pole spent upright (`upright=`) for each
  episode and on average.
- The comparison tables in `rl/policies/README.md` use one rule for both controllers:
  the pole stays within 10 deg of upright for the last 5 s of the episode.

## Plain simulation

    python -m simulation.view                    # no controller; arrows push the cart, R resets
    python -m simulation.view --random-friction

## Tests

    python -m pytest -q tests

The firmware tests compile `src/firmware/control` with `gcc` and are skipped when `gcc`
is missing. The RL tests are skipped without `torch`.

## ESP32 headers

The firmware uses three generated headers. Regenerate them after changing the rig
constants, the LQR settings or the policies, and commit them:

    python -m lqr.export_header         # lqr/lqr_gains.h
    python -m lqr.export_rig_header     # lqr/rig_constants.h
    python -m rl.export_header          # rl/rl_policy.h

The C code in `src/firmware/control` (C99, float32, no allocation) uses them in place:
compile with `-I src/models/lqr -I src/models/rl` and link with `-lm`. Every 5 ms
(200 Hz):

```c
#include "pendulum_controller.h"

static PendulumStateEstimator estimator;
static PendulumController controller;

void setup_control(void) {
    pendulum_state_estimator_reset(&estimator);
    pendulum_controller_init(&controller);
}

/* cart_counts: 0 at the track centre; pole_counts: 0 upright. Both non-wrapping int32. */
float control_tick(PendulumMode mode, int32_t cart_counts, int32_t pole_counts) {
    PendulumState state = pendulum_state_estimator_update(&estimator, cart_counts, pole_counts);
    return pendulum_controller_step(&controller, mode, &state);  /* motor command in [-1, 1] */
}
```

The command is the PWM duty with its sign as the direction. `PENDULUM_MODE_STOP`
always returns 0. Beyond the travel limit the command stays 0 until the mode changes.
