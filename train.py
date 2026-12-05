import argparse
from functools import partial
from itertools import product

import gym
import numpy as np

from monza_env import MonzaEnv
from monza_env.action_parser import parse_action
from monza_env.batch import REVERSE_BRAKE, BatchMonzaEnv
from monza_env.done_conditions import termination_condition, truncation_condition
from monza_env.obs_builder import build_observation
from monza_env.reward_function import get_reward
from monza_env.state_mutator import mutate_state


PPO_ACTIONS = np.array(list(product(
    (-1, -0.5, -0.25, -0.1, 0, 0.1, 0.25, 0.5, 1),
    (REVERSE_BRAKE, -1, -0.5, 0, 0.5, 1),
)), dtype=np.float32)


class PPOEnv:
    def __init__(self, env=None):
        self.env = env if env is not None else MonzaEnv(random_start=True)
        self.action_space = gym.spaces.Box(-1.0, 1.0, (2,), dtype=np.float32)
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, self.env.observation_space.shape, dtype=np.float32)
        self.seeded = False

    def reset(self):
        seed = None if self.seeded else int(self.action_space.np_random.integers(2**32))
        self.seeded = True
        return self.env.reset(seed=seed)[0]

    def step(self, actions):
        steer, drive = np.clip(np.asarray(actions).reshape(2), -1, 1)
        action = np.array([steer, max(drive, 0), max(-drive, 0), 0, 0], dtype=np.float32)
        observation, reward, terminated, truncated, info = self.env.step(action, observe=False)
        if terminated or truncated:
            return observation, reward, terminated, truncated, info
        observation, next_reward, terminated, truncated, info = self.env.step(action)
        return observation, reward + next_reward, terminated, truncated, info

    def close(self):
        self.env.close()


def build_env(renderer=None):
    return PPOEnv(MonzaEnv(random_start=True, state_mutator=mutate_state, obs_builder=build_observation,
                           action_parser=parse_action, reward_fn=get_reward, termination_cond=termination_condition,
                           truncation_cond=truncation_condition, renderer=renderer))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--threads', '--processes', type=int, default=16)
    parser.add_argument('--envs-per-thread', '--envs-per-process', type=int, default=16)
    policy = parser.add_mutually_exclusive_group()
    policy.add_argument('--sac', action='store_true')
    policy.add_argument('--discrete-ppo', action='store_true', help='Use a categorical steering and drive lookup table')
    parser.add_argument('--random-spawn-steps', type=int, help='PPO steps before respawns switch to the starting line')
    parser.add_argument('--steering-blend', action='store_true', help='Blend steering around the sampled discrete PPO action')
    parser.add_argument('--eval-every-steps', type=int, default=5_000_000,
                        help='Discrete PPO steps between three-lap evaluations at checkpoints (0 disables)')
    parser.add_argument('--features', choices=('sophy', 'sophy-tires', 'fuchs'),
                        help='Observation preset (default: sophy-tires for SAC, sophy for PPO)')
    args = parser.parse_args()
    if args.threads < 1 or args.envs_per_thread < 1:
        parser.error('--threads and --envs-per-thread must be positive')
    if args.random_spawn_steps is not None and (args.sac or args.random_spawn_steps < 1):
        parser.error('--random-spawn-steps must be positive and is only supported with PPO')
    if args.steering_blend and not args.discrete_ppo:
        parser.error('--steering-blend requires --discrete-ppo')
    if args.eval_every_steps < 0:
        parser.error('--eval-every-steps must be nonnegative')
    features = args.features or ('sophy-tires' if args.sac else 'sophy')
    if args.sac:
        from sac import train
        return train(partial(BatchMonzaEnv, features=features), args.threads, args.envs_per_thread, features)
    import rlgym_ppo.learner
    from collector import TrainingMetrics, VectorAgent, VectorLearner, gpu_buffer
    action_table = PPO_ACTIONS if args.discrete_ppo else None
    rlgym_ppo.learner.BatchedAgentManager = partial(VectorAgent, envs_per_thread=args.envs_per_thread,
                                                  action_table=action_table, random_spawn_steps=args.random_spawn_steps,
                                                  steering_blend=args.steering_blend)
    rlgym_ppo.learner.ExperienceBuffer = gpu_buffer
    learner = VectorLearner(partial(BatchMonzaEnv, features=features, race_launch=True, racing_line_reward=True),
                  n_proc=args.threads, metrics_logger=TrainingMetrics(),
                  log_to_wandb=True, wandb_project_name="roarsim", timestep_limit=10**18,
                  checkpoints_save_folder="data/checkpoints/roarsim-discrete-ppo" if args.discrete_ppo else None,
                  policy_layer_sizes=(512,) * 4, critic_layer_sizes=(1024,) * 4,
                  policy_lr=1e-4, critic_lr=1e-4, ppo_epochs=3)
    if args.discrete_ppo and args.eval_every_steps:
        from ppo_eval_schedule import ThreeLapEvaluation
        learner.after_checkpoint = ThreeLapEvaluation(args.eval_every_steps, action_table, features)
        learner.after_checkpoint.define_metrics(learner.wandb_run)
    learner.learn()


if __name__ == '__main__':
    main()
