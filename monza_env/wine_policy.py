import argparse

import numpy as np


def logits(obs, policy, dtype=np.float32):
    x = np.clip((obs - policy["obs_mean"]) / policy["obs_std"], -5, 5).astype(dtype)
    for i in (0, 3, 6, 9, 12):
        x = x @ policy[f"net.{i}.weight"].T + policy[f"net.{i}.bias"]
        if i != 12:
            x = np.maximum(x, 0)
    return x


def sample_controls(obs, policy, noise):
    canonical = obs.astype(np.float64)
    canonical[:, 3:6] = np.round(canonical[:, 3:6], 5)
    mean, log_std = np.split(logits(canonical, policy, np.float64)[0], 2)
    steer, drive = np.round(np.tanh(mean + np.exp(np.clip(log_std, -20, 2)) * noise), 6)
    return float(steer), float(max(drive, 0)), float(max(-drive, 0))


def export(checkpoint, output):
    import torch

    data = torch.load(checkpoint, map_location="cpu", weights_only=False)
    params = data["actor"]
    policy = {key: value.numpy() for key, value in params.items()}
    policy.update(obs_mean=data["obs_mean"], obs_std=data["obs_std"])
    sample = data["obs_mean"] + np.random.default_rng(123).normal(size=(4, len(data["obs_mean"]))) * data["obs_std"]
    x = torch.as_tensor(np.clip((sample - data["obs_mean"]) / data["obs_std"], -5, 5), dtype=torch.float32)
    for i in (0, 3, 6, 9, 12):
        x = torch.nn.functional.linear(x, params[f"net.{i}.weight"], params[f"net.{i}.bias"])
        if i != 12:
            x = x.relu()
    np.testing.assert_allclose(logits(sample, policy), x.numpy(), rtol=2e-5, atol=2e-5)
    np.savez(output, **policy)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("policy")
    parser.add_argument("--export", metavar="CHECKPOINT", required=True)
    args = parser.parse_args()
    export(args.export, args.policy)
