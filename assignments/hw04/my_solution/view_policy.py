"""Render a final checkpoint without learning. Run from the repository root:

    python assignments/hw04/my_solution/view_policy.py --method reinforce --seed 0
    python assignments/hw04/my_solution/view_policy.py --method baseline --seed 0
"""
import argparse

import gymnasium as gym
import torch

from policy_gradient import CONFIG, METHODS, Policy, run_episode
from train import CHECKPOINTS


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--method', choices=METHODS, required=True)
    parser.add_argument('--seed', type=int, choices=(0, 1, 2), required=True)
    parser.add_argument('--episodes', type=int, default=1)
    args = parser.parse_args()

    path = CHECKPOINTS / f'{args.method}_seed{args.seed}.pt'
    if not path.exists():
        parser.error(f'{path} is missing; create it with train.py '
                     f'--method {args.method} --seed {args.seed}')
    policy = Policy()
    policy.load_state_dict(torch.load(path, weights_only=True))
    print(f'Loaded final checkpoint {path}')

    env = gym.make(CONFIG['env'], render_mode='human')
    try:
        for i in range(args.episodes):
            generator = torch.Generator().manual_seed(CONFIG['eval_sampling_seed_base'] + i)
            rewards = run_episode(env, policy, generator, CONFIG['eval_reset_seeds'][0] + i)[2]
            print(f'Episode {i}: steps={len(rewards)}, return={sum(rewards):.1f}')
    except KeyboardInterrupt:
        pass
    finally:
        env.close()


if __name__ == '__main__':
    main()
