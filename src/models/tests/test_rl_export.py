"""Tests for the RL policy C header export (need torch and stable-baselines3; the C ones gcc)."""

from __future__ import annotations

import math
import re
import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("torch")
pytest.importorskip("stable_baselines3")

from rl.export_header import (  # noqa: E402
    BALANCE_POLICY_PATH,
    DEFAULT_OUTPUT_PATH,
    SWINGUP_POLICY_PATH,
    load_policy,
    render_header,
)
from rl.wrappers import (  # noqa: E402
    ACTION_SMOOTHING_PREVIOUS_WEIGHT,
    BALANCE_FALL_ANGLE_RADIANS,
    RL_CATCH_ENTER_ANGLE_RADIANS,
    RL_CATCH_ENTER_ANGULAR_SPEED_RADIANS_PER_SECOND,
)
from simulation import params  # noqa: E402
from simulation.env import wrap_angle_radians  # noqa: E402

FORWARD_TOLERANCE = 1e-4
STEP_TOLERANCE = 1e-4
RANDOM_OBSERVATIONS = 200

HARNESS = r"""
#include <stdio.h>
#include <string.h>
#include "rl_policy.h"

int main(int argc, char **argv)
{
    float v[6];
    if (argc > 1 && strcmp(argv[1], "forward") == 0) {
        while (scanf("%f %f %f %f %f %f", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) == 6) {
            printf("%.9g %.9g\n", rl_balance_action(v), rl_swingup_action(v));
        }
    } else {
        RlControllerState state;
        rl_controller_reset(&state);
        while (scanf("%f %f %f %f", &v[0], &v[1], &v[2], &v[3]) == 4) {
            float command = rl_controller_step(&state, v[0], v[1], v[2], v[3]);
            printf("%.9g %d\n", command, state.balance_engaged);
        }
    }
    return 0;
}
"""


@pytest.fixture(scope="module")
def models():
    return load_policy(BALANCE_POLICY_PATH), load_policy(SWINGUP_POLICY_PATH)


@pytest.fixture(scope="module")
def harness(tmp_path_factory):
    """Compile the header with a small main; skipped when gcc is missing."""
    compiler = shutil.which("gcc")
    if compiler is None:
        pytest.skip("gcc is not installed")
    directory = tmp_path_factory.mktemp("rl_harness")
    source = directory / "harness.c"
    source.write_text(HARNESS, encoding="utf-8")
    executable = directory / "harness"
    subprocess.run(
        [
            compiler, "-std=c99", "-Wall", "-Wextra", "-Werror",
            "-I", str(DEFAULT_OUTPUT_PATH.parent), str(source), "-o", str(executable), "-lm",
        ],
        check=True,
    )
    return executable


def _run(executable: Path, mode: str, rows: np.ndarray) -> np.ndarray:
    text = "\n".join(" ".join(f"{value:.9g}" for value in row) for row in rows) + "\n"
    result = subprocess.run(
        [str(executable), mode], input=text, capture_output=True, text=True, check=True
    )
    return np.array([[float(item) for item in line.split()] for line in result.stdout.splitlines()])


def _deterministic_action(model, observation: np.ndarray) -> float:
    action, _ = model.predict(observation.astype(np.float32), deterministic=True)
    return float(np.clip(action[0], -1, 1))


def test_committed_header_is_up_to_date() -> None:
    """Regenerate with ``python -m rl.export_header`` when this fails."""
    assert DEFAULT_OUTPUT_PATH.read_text(encoding="utf-8") == render_header()


def test_header_is_guarded_lf_only_and_holds_both_actors() -> None:
    header = DEFAULT_OUTPUT_PATH.read_bytes().decode("utf-8")
    assert "\r" not in header
    assert header.count("#ifndef BALERION_RL_POLICY_H") == 1
    assert header.rstrip().endswith("#endif /* BALERION_RL_POLICY_H */")
    sizes = dict(re.findall(r"static const float (RL_\w+)\[(\d+)\]", header))
    for prefix in ("RL_BALANCE", "RL_SWINGUP"):
        assert int(sizes[f"{prefix}_HIDDEN1_WEIGHTS"]) == 64 * 6
        assert int(sizes[f"{prefix}_HIDDEN2_WEIGHTS"]) == 64 * 64
        assert int(sizes[f"{prefix}_OUTPUT_WEIGHTS"]) == 64
        assert int(sizes[f"{prefix}_OUTPUT_BIASES"]) == 1
    assert "#define RL_MAX_FORCE_NEWTONS (" in header
    assert not any("VALUE" in name for name in sizes)


def test_c_forward_matches_torch(harness, models) -> None:
    generator = np.random.default_rng(0)
    angles = generator.uniform(-math.pi, math.pi, RANDOM_OBSERVATIONS)
    observations = np.stack(
        [
            generator.uniform(-1.0, 1.0, RANDOM_OBSERVATIONS),
            np.cos(angles),
            np.sin(angles),
            generator.uniform(-1.5, 1.5, RANDOM_OBSERVATIONS),
            generator.uniform(-12.0, 12.0, RANDOM_OBSERVATIONS),
            generator.uniform(-1.0, 1.0, RANDOM_OBSERVATIONS),
        ],
        axis=1,
    ).astype(np.float32)
    c_actions = _run(harness, "forward", observations)
    assert c_actions.shape == (RANDOM_OBSERVATIONS, 2)
    for column, model in enumerate(models):
        expected = np.array([_deterministic_action(model, row) for row in observations])
        error = float(np.max(np.abs(c_actions[:, column] - expected)))
        print(f"max abs error, policy {column}: {error:.3e}")
        assert error < FORWARD_TOLERANCE


def _python_controller(models, measured_states):
    """The hand-over and filter rule of RlCatchWrapper, on scripted measured states."""
    balance_model, swingup_model = models
    engaged = False
    previous_command = 0.0
    results = []
    for x, theta, x_dot, theta_dot in measured_states:
        angle = abs(wrap_angle_radians(theta))
        speed = abs(theta_dot)
        if (
            not engaged
            and angle < RL_CATCH_ENTER_ANGLE_RADIANS
            and speed < RL_CATCH_ENTER_ANGULAR_SPEED_RADIANS_PER_SECOND
        ):
            engaged = True
        elif engaged and angle > BALANCE_FALL_ANGLE_RADIANS:
            engaged = False
        observation = np.array(
            [
                x / params.CART_CENTER_TRAVEL_LIMIT_METERS,
                math.cos(theta),
                math.sin(theta),
                x_dot,
                theta_dot,
                previous_command,
            ],
            dtype=np.float32,
        )
        if engaged:
            command = (
                ACTION_SMOOTHING_PREVIOUS_WEIGHT * previous_command
                + (1.0 - ACTION_SMOOTHING_PREVIOUS_WEIGHT)
                * _deterministic_action(balance_model, observation)
            )
        else:
            command = _deterministic_action(swingup_model, observation)
        previous_command = command
        results.append((command, engaged))
    return results


def test_c_step_reproduces_the_handover_and_filter(harness, models) -> None:
    two_pi = 2 * math.pi
    states = [
        (0.0, math.pi, 0.0, 0.0),  # hanging: swing-up
        (0.02, 2.8, 0.1, 3.0),
        (0.05, 1.2, 0.3, 4.0),
        (0.05, 0.1, 0.2, 5.0),  # near upright but too fast: still swing-up
        (0.04, 0.12, 0.1, 1.5),  # hand-over, filter starts from the swing-up command
        (0.04, 0.10, 0.05, 0.8),
        (0.03, 0.05, 0.0, 0.2),
        (0.03, 0.02, -0.02, -0.1),
        (0.03, 0.3, 0.1, 2.5),  # still engaged between 0.15 and 0.52 rad
        (0.02, 0.6, 0.2, 3.0),  # past the fall angle: back to swing-up
        (0.02, 0.4, 0.2, 3.0),  # outside the enter angle: swing-up stays in charge
        (0.02, two_pi + 0.05, 0.0, 0.5),  # unwrapped angle near upright: hand-over again
        (0.02, -two_pi + 0.03, 0.0, -0.4),
        (0.02, 0.04, 0.0, 0.1),
        (0.01, -0.2, 0.0, 0.0),
        (0.01, 0.0, 0.0, 0.0),
    ]
    expected = _python_controller(models, states)
    actual = _run(harness, "step", np.array(states))
    assert actual.shape == (len(states), 2)
    assert [bool(flag) for flag in actual[:, 1]] == [engaged for _, engaged in expected]
    assert any(engaged for _, engaged in expected)
    assert not all(engaged for _, engaged in expected)
    np.testing.assert_allclose(actual[:, 0], [c for c, _ in expected], atol=STEP_TOLERANCE)
