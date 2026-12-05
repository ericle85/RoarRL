from copy import deepcopy

import numpy as np
import torch

from monza_env.action_parser import SteeringBlend
from monza_env.batch import BatchMonzaEnv


@torch.inference_mode()
def evaluate_three_laps(policy, obs_stats, action_table, features):
    model = deepcopy(policy.model).cpu().eval()
    mean = np.array(obs_stats.mean, dtype=np.float32)
    std = np.array(obs_stats.std, dtype=np.float32)
    blend = SteeringBlend(action_table)
    env = BatchMonzaEnv(1, 1, 123, features=features, race_launch=True)
    try:
        obs = env.reset(competition_spawn=True)
        while True:
            inputs = np.clip((obs - mean) / std, -5, 5)
            probabilities = model(torch.from_numpy(inputs)).numpy()
            actions = blend(probabilities, probabilities.argmax(axis=1))
            obs, _, done, truncated, info = env.step(slice(None), actions, training=True, competition_spawn=True)
            if done.item() or truncated.item():
                return float(info.completion_times_seconds.item()) if info.completed.item() else None
    finally:
        env.close()
