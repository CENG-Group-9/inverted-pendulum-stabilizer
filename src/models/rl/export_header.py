"""Write the two trained RL policies as a C header for the ESP32 firmware.

Run from ``src/models`` (needs torch and stable-baselines3)::

    python -m rl.export_header
    python -m rl.export_header --output path/to/rl_policy.h

The header holds the actor of ``policies/balance_ppo.zip`` and
``policies/swingup_ppo.zip`` (weights and biases, no value net), a pure C99 forward
pass for each, and a small controller that applies the hand-over and filter rule of
``rl.wrappers.RlCatchWrapper``. With it alone, firmware supplies the measured state once
per control period and gets back the normalized force command. The rule is written out
in ``ALGORITHM_COMMENT`` below; keep it in step with ``rl/wrappers.py``, and
``tests/test_rl_export.py`` will notice a stale ``rl_policy.h``.
"""

from __future__ import annotations

import argparse
from pathlib import Path

from lqr.export_header import c_float_literal, c_literal
from rl.wrappers import (
    ACTION_SMOOTHING_PREVIOUS_WEIGHT,
    BALANCE_FALL_ANGLE_RADIANS,
    RL_CATCH_ENTER_ANGLE_RADIANS,
    RL_CATCH_ENTER_ANGULAR_SPEED_RADIANS_PER_SECOND,
)
from simulation import params

POLICY_DIRECTORY = Path(__file__).resolve().parent / "policies"
BALANCE_POLICY_PATH = POLICY_DIRECTORY / "balance_ppo.zip"
SWINGUP_POLICY_PATH = POLICY_DIRECTORY / "swingup_ppo.zip"
DEFAULT_OUTPUT_PATH = Path(__file__).resolve().parent / "rl_policy.h"
HEADER_GUARD = "BALERION_RL_POLICY_H"
OBSERVATION_SIZE = 6
HIDDEN_SIZE = 64
VALUES_PER_LINE = 6

ALGORITHM_COMMENT = """\
Controller algorithm. It is identical to rl.wrappers.RlCatchWrapper.step with the two
policies of src/models/rl/policies. Names below are the macros of this file without the
RL_ prefix. Units are SI: meters, seconds, radians. Pole angle 0 is upright and pi is
hanging down. A positive command pushes the cart toward positive position; +1 is
MAX_FORCE_NEWTONS.

Policy: a tanh MLP, observation (6) -> 64 -> 64 -> 1. Both hidden layers use tanh, the
output layer is linear and the result is clipped to [-1, 1]. rl_balance_action() and
rl_swingup_action() compute exactly that from the weight arrays of this file. Weights are
stored row-major as [output][input]: W[o * inputs + i].

Observation (rl_controller_step builds it itself):
  [x / CART_TRAVEL_LIMIT_METERS, cos(theta), sin(theta), x_dot, theta_dot, previous_command]
with the measured cart position x (m), cart velocity x_dot (m/s), pole angle theta (rad,
not wrapped; cos and sin do not need it) and pole angular velocity theta_dot (rad/s).
previous_command is the command returned by the previous period (0 after reset).

Persistent state (RlControllerState), reset at the start of every episode:
  balance_engaged = false      previous_command = 0.0

Run once per control period, at CONTROL_FREQUENCY_HERTZ, with the measured state:
1. Hand-over test, with theta_wrapped = floored_mod(theta + pi, 2 * pi) - pi in [-pi, pi).
   If not balance_engaged and |theta_wrapped| < ENTER_ANGLE_RADIANS and
   |theta_dot| < ENTER_ANGULAR_SPEED_RADIANS_PER_SECOND: balance_engaged = true.
   The balance filter starts from previous_command (the last command sent, whichever
   policy made it), so nothing needs seeding.
   Else if balance_engaged and |theta_wrapped| > FALL_ANGLE_RADIANS: balance_engaged =
   false and swing-up is in charge again.
2. Build the observation above.
3. Balance engaged: command = SMOOTHING_PREVIOUS_WEIGHT * previous_command +
   (1 - SMOOTHING_PREVIOUS_WEIGHT) * rl_balance_action(observation).
   Not engaged: command = rl_swingup_action(observation), with no filter.
4. previous_command = command; send command to the motor driver.
"""

C_CODE = """\
static inline float rl_clip_command(float value)
{
    return value > 1.0f ? 1.0f : (value < -1.0f ? -1.0f : value);
}

/* tanh MLP 6 -> 64 -> 64 -> 1, output clipped to [-1, 1]. */
static inline float rl_forward(const float *hidden1_weights, const float *hidden1_biases,
                               const float *hidden2_weights, const float *hidden2_biases,
                               const float *output_weights, const float *output_biases,
                               const float *observation)
{
    float first[RL_HIDDEN_SIZE];
    float second[RL_HIDDEN_SIZE];
    float output = output_biases[0];
    int row;
    int column;
    for (row = 0; row < RL_HIDDEN_SIZE; ++row) {
        float sum = hidden1_biases[row];
        for (column = 0; column < RL_OBSERVATION_SIZE; ++column) {
            sum += hidden1_weights[row * RL_OBSERVATION_SIZE + column] * observation[column];
        }
        first[row] = tanhf(sum);
    }
    for (row = 0; row < RL_HIDDEN_SIZE; ++row) {
        float sum = hidden2_biases[row];
        for (column = 0; column < RL_HIDDEN_SIZE; ++column) {
            sum += hidden2_weights[row * RL_HIDDEN_SIZE + column] * first[column];
        }
        second[row] = tanhf(sum);
    }
    for (column = 0; column < RL_HIDDEN_SIZE; ++column) {
        output += output_weights[column] * second[column];
    }
    return rl_clip_command(output);
}

/* Normalized force command in [-1, 1] of the balance policy for a 6-value observation. */
static inline float rl_balance_action(const float *observation)
{
    return rl_forward(RL_BALANCE_HIDDEN1_WEIGHTS, RL_BALANCE_HIDDEN1_BIASES,
                      RL_BALANCE_HIDDEN2_WEIGHTS, RL_BALANCE_HIDDEN2_BIASES,
                      RL_BALANCE_OUTPUT_WEIGHTS, RL_BALANCE_OUTPUT_BIASES, observation);
}

/* Normalized force command in [-1, 1] of the swing-up policy for a 6-value observation. */
static inline float rl_swingup_action(const float *observation)
{
    return rl_forward(RL_SWINGUP_HIDDEN1_WEIGHTS, RL_SWINGUP_HIDDEN1_BIASES,
                      RL_SWINGUP_HIDDEN2_WEIGHTS, RL_SWINGUP_HIDDEN2_BIASES,
                      RL_SWINGUP_OUTPUT_WEIGHTS, RL_SWINGUP_OUTPUT_BIASES, observation);
}

typedef struct {
    int balance_engaged;
    float previous_command;
} RlControllerState;

/* Call at the start of every episode. */
static inline void rl_controller_reset(RlControllerState *state)
{
    state->balance_engaged = 0;
    state->previous_command = 0.0f;
}

/* One control period. The inputs are the measured state; the result is the normalized
 * force command (+1 is RL_MAX_FORCE_NEWTONS toward positive position). */
static inline float rl_controller_step(RlControllerState *state,
                                       float cart_position_meters,
                                       float pole_angle_radians,
                                       float cart_velocity_meters_per_second,
                                       float pole_angular_velocity_radians_per_second)
{
    const float pi = 3.14159265358979f;
    float wrapped = fmodf(pole_angle_radians + pi, 2.0f * pi);
    float angle;
    float speed = fabsf(pole_angular_velocity_radians_per_second);
    float observation[RL_OBSERVATION_SIZE];
    float command;
    if (wrapped < 0.0f) {
        wrapped += 2.0f * pi;
    }
    angle = fabsf(wrapped - pi);
    if (!state->balance_engaged && angle < RL_ENTER_ANGLE_RADIANS
        && speed < RL_ENTER_ANGULAR_SPEED_RADIANS_PER_SECOND) {
        state->balance_engaged = 1;
    } else if (state->balance_engaged && angle > RL_FALL_ANGLE_RADIANS) {
        state->balance_engaged = 0;
    }
    observation[0] = cart_position_meters / RL_CART_TRAVEL_LIMIT_METERS;
    observation[1] = cosf(pole_angle_radians);
    observation[2] = sinf(pole_angle_radians);
    observation[3] = cart_velocity_meters_per_second;
    observation[4] = pole_angular_velocity_radians_per_second;
    observation[5] = state->previous_command;
    if (state->balance_engaged) {
        command = RL_SMOOTHING_PREVIOUS_WEIGHT * state->previous_command
                  + (1.0f - RL_SMOOTHING_PREVIOUS_WEIGHT) * rl_balance_action(observation);
    } else {
        command = rl_swingup_action(observation);
    }
    state->previous_command = command;
    return command;
}
"""


def load_policy(path: Path):
    """The saved PPO policy as an SB3 model (imports torch and stable-baselines3)."""
    from stable_baselines3 import PPO

    from rl.policy_io import load_policy_weights
    from rl.wrappers import BalanceWrapper
    from simulation.env import CartPoleEnv

    return load_policy_weights(
        PPO("MlpPolicy", BalanceWrapper(CartPoleEnv()), device="cpu"), path
    )


def actor_arrays(model) -> list[tuple[str, list[float]]]:
    """Actor weights and biases of one model as (name, flat values), checked for shape."""
    import torch

    network = model.policy.mlp_extractor.policy_net
    layers = [module for module in network if isinstance(module, torch.nn.Linear)]
    activations = [module for module in network if not isinstance(module, torch.nn.Linear)]
    if len(layers) != 2 or len(activations) != 2 or not all(
        isinstance(activation, torch.nn.Tanh) for activation in activations
    ):
        raise ValueError(f"expected two Linear + Tanh hidden layers, got {network}")
    action_layer = model.policy.action_net
    tensors = [
        ("HIDDEN1_WEIGHTS", layers[0].weight, (HIDDEN_SIZE, OBSERVATION_SIZE)),
        ("HIDDEN1_BIASES", layers[0].bias, (HIDDEN_SIZE,)),
        ("HIDDEN2_WEIGHTS", layers[1].weight, (HIDDEN_SIZE, HIDDEN_SIZE)),
        ("HIDDEN2_BIASES", layers[1].bias, (HIDDEN_SIZE,)),
        ("OUTPUT_WEIGHTS", action_layer.weight, (1, HIDDEN_SIZE)),
        ("OUTPUT_BIASES", action_layer.bias, (1,)),
    ]
    arrays = []
    for name, tensor, expected in tensors:
        if tuple(tensor.shape) != expected:
            raise ValueError(f"{name}: expected shape {expected}, got {tuple(tensor.shape)}")
        arrays.append((name, tensor.detach().cpu().double().flatten().tolist()))
    return arrays


def _array_lines(name: str, values: list[float]) -> list[str]:
    """One ``static const float`` array, several values per line."""
    lines = [f"static const float {name}[{len(values)}] = {{"]
    for start in range(0, len(values), VALUES_PER_LINE):
        chunk = values[start : start + VALUES_PER_LINE]
        lines.append("    " + ", ".join(c_float_literal(value) for value in chunk) + ",")
    lines.append("};")
    return lines


def header_constants() -> dict[str, float | int]:
    """The scalar macros, by name without the RL_ prefix."""
    return {
        "OBSERVATION_SIZE": OBSERVATION_SIZE,
        "HIDDEN_SIZE": HIDDEN_SIZE,
        "CART_TRAVEL_LIMIT_METERS": params.CART_CENTER_TRAVEL_LIMIT_METERS,
        "MAX_FORCE_NEWTONS": params.MAX_FORCE_NEWTONS,
        "CONTROL_FREQUENCY_HERTZ": params.CONTROL_FREQUENCY_HERTZ,
        "ENTER_ANGLE_RADIANS": RL_CATCH_ENTER_ANGLE_RADIANS,
        "ENTER_ANGULAR_SPEED_RADIANS_PER_SECOND": RL_CATCH_ENTER_ANGULAR_SPEED_RADIANS_PER_SECOND,
        "FALL_ANGLE_RADIANS": BALANCE_FALL_ANGLE_RADIANS,
        "SMOOTHING_PREVIOUS_WEIGHT": ACTION_SMOOTHING_PREVIOUS_WEIGHT,
    }


def render_header() -> str:
    """The header text."""
    comment_lines = [("  " + line).rstrip() for line in ALGORITHM_COMMENT.splitlines()]
    lines = [
        "/* Generated by src/models/rl/export_header.py. Do not edit by hand. */",
        "/*",
        *comment_lines,
        "*/",
        f"#ifndef {HEADER_GUARD}",
        f"#define {HEADER_GUARD}",
        "",
        "#include <math.h>",
        "",
    ]
    for name, value in header_constants().items():
        lines.append(f"#define RL_{name} ({c_literal(value)})")
    for prefix, path in (("BALANCE", BALANCE_POLICY_PATH), ("SWINGUP", SWINGUP_POLICY_PATH)):
        lines += ["", f"/* Actor of policies/{path.name}. */"]
        for name, values in actor_arrays(load_policy(path)):
            lines += _array_lines(f"RL_{prefix}_{name}", values)
    lines += ["", *C_CODE.splitlines(), "", f"#endif /* {HEADER_GUARD} */", ""]
    return "\n".join(lines)


def main() -> None:
    """Write the header file."""
    parser = argparse.ArgumentParser(
        description="Export the balance and swing-up RL policies as a C header."
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=DEFAULT_OUTPUT_PATH,
        help=f"header path (default: {DEFAULT_OUTPUT_PATH})",
    )
    arguments = parser.parse_args()
    with arguments.output.open("w", encoding="utf-8", newline="\n") as header_file:
        header_file.write(render_header())
    print(f"wrote {arguments.output}")


if __name__ == "__main__":
    main()
