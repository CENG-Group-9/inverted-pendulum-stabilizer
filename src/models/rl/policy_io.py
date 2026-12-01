"""Load saved policy weights.

``PPO.load`` streams ``policy.pth`` straight out of the zip, which newer torch
versions refuse to read; reading it into memory first works.
"""

from __future__ import annotations

import io
import zipfile
from pathlib import Path

import torch
from stable_baselines3.common.base_class import BaseAlgorithm


def load_policy_weights(model: BaseAlgorithm, model_path: Path) -> BaseAlgorithm:
    """Copy the policy weights saved in ``model_path`` into ``model``."""
    with zipfile.ZipFile(model_path) as archive:
        policy_bytes = archive.read("policy.pth")
    state = torch.load(io.BytesIO(policy_bytes), map_location="cpu", weights_only=True)
    model.policy.load_state_dict(state)
    return model
