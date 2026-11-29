import json
import sys
import numpy as np
import torch
from pathlib import Path
from monza_env.batch import BatchMonzaEnv, FRAME_SECONDS
from rlgym_ppo.ppo.discrete_policy import DiscreteFF
from train import PPO_ACTIONS

checkpoint = Path(sys.argv[1])
stats = json.loads((checkpoint / "BOOK_KEEPING_VARS.json").read_text())["obs_running_stats"]
mean = np.asarray(stats["mean"], dtype=np.float32)
variance = np.asarray(stats["var"], dtype=np.float32) / (stats["count"] - 1)
std = np.sqrt(np.where(variance == 0, 1, variance))
torch.set_num_threads(2)
torch.manual_seed(1128)
assert PPO_ACTIONS.shape == (77, 2)
policy = DiscreteFF(mean.size, len(PPO_ACTIONS), (512,) * 4, "cpu")
policy.load_state_dict(torch.load(checkpoint / "PPO_POLICY.pt", map_location="cpu", weights_only=True))
env = BatchMonzaEnv(100, 2, 1128, features="sophy-tires")
obs = env.reset(competition_spawn=True)
active = env.indices
results = {}
print(f"Evaluating checkpoint {checkpoint.name}, {len(active)} starts, categorical sampling", flush=True)
try:
    with torch.inference_mode():
        for tick in range(0, env.env.max_steps, 2):
            if not len(active):
                break
            inputs = np.clip((obs - mean) / std, -5, 5).astype(np.float32)
            indices, _ = policy.get_action(inputs)
            steer, drive = PPO_ACTIONS[indices.numpy()].T
            controls = np.zeros((len(active), 5), dtype=np.float32)
            controls[:, 0], controls[:, 1], controls[:, 2] = steer, np.maximum(drive, 0), np.maximum(-drive, 0)
            for j in range(2):
                _, done, trunc, crash, finish, features = env.advance(active, controls)
                ended = done | trunc
                for i in np.flatnonzero(ended):
                    results[int(active[i])] = dict(result="finish" if finish[i] else "crash" if crash[i] else "stuck" if done[i] else "timeout",
                        seconds=round((tick + j + 1) * FRAME_SECONDS, 2), distance_m=float(env.lap_distance[active[i]]))
                active, controls = active[~ended], controls[~ended]
                if not len(active):
                    break
                if j == 1:
                    obs = env.observe(*(feature[~ended] for feature in features))
            if tick % 1000 == 0:
                print(f"tick {tick}, {len(results)} ended", flush=True)
finally:
    env.close()
assert len(results) == 100
print(json.dumps(dict(checkpoint=int(checkpoint.name), results=results), sort_keys=True), flush=True)
