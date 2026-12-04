"""No-learning sanity check for the nominal TD3 environment."""

from __future__ import annotations

import math

import numpy as np

from simulation import params
from rl.td3_env import TD3CartPoleEnv


def main() -> None:
    assert math.isclose(params.CART_MASS_KILOGRAMS, 0.2, abs_tol=1e-9)
    assert math.isclose(params.POLE_ASSEMBLY.mass_kilograms, 0.04, abs_tol=1e-9)
    assert math.isclose(params.POLE_ROD_LENGTH_METERS, 0.5, abs_tol=1e-9)
    assert math.isclose(params.CART_CENTER_TRAVEL_LIMIT_METERS, 0.3565, abs_tol=1e-9)

    env = TD3CartPoleEnv(training=True)
    try:
        observation, info = env.reset(seed=0)
        print("Observation size:", observation.shape)
        print("Observation:", np.round(observation, 3))
        print("Initial type:", info["start_type"])
        print("Action range:", env.action_space.low, env.action_space.high)
        print("TD3 decision frequency: 100 Hz")
        print("Episode limit: 20 seconds")

        transitions = 0
        total_reward = 0.0
        for k in range(100):
            a = np.array([0.25 * math.sin(k / 10)], dtype=np.float32)
            observation, reward, terminated, truncated, info = env.step(a)
            assert observation.shape == (6,)
            assert np.all(np.isfinite(observation))
            assert math.isfinite(reward)
            transitions += 1
            total_reward += reward
            if terminated or truncated:
                break
        print("Steps tested:", transitions)
        print("Total reward:", round(total_reward, 3))
        print("Max |cart x|:", round(info["max_abs_cart_meters"], 4), "m")
        print("Termination:", info["termination_reason"])
        # Hard joint limits can hold the cart on the endpoint indefinitely.
        # Ensure our RL task terminates before that occurs.
        env.reset(seed=1, options={
            "cart_position_meters": params.CART_CENTER_TRAVEL_LIMIT_METERS - 0.001,
            "pole_angle_radians": math.pi,
        })
        _, _, near_limit_done, _, near_limit_info = env.step(np.array([0.0], dtype=np.float32))
        assert near_limit_done, "Track endpoint must end the episode"
        assert near_limit_info["termination_reason"] == "track_limit_guard"
        print("Track-limit termination: PASSED")
        print("TD3 ENV SMOKE TEST PASSED")
    finally:
        env.close()


if __name__ == "__main__":
    main()
