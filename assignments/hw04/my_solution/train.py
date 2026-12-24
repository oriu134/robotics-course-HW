"""Train one or all required runs. Run from the repository root:

    python assignments/hw04/my_solution/train.py                       # all six runs
    python assignments/hw04/my_solution/train.py --method baseline --seed 1
    python assignments/hw04/my_solution/train.py --pilot               # short debug run
"""
import argparse
import csv
import json
import platform
import random
import time
from pathlib import Path

import gymnasium as gym
import mujoco
import numpy as np
import torch

from policy_gradient import (CONFIG, METHODS, Policy, evaluate, fit_value, make_network,
                             policy_step, reward_to_go, run_episode)

ROOT = Path(__file__).resolve().parents[3]
CHECKPOINTS = ROOT / 'build' / 'hw04' / 'checkpoints'
RESULTS = Path(__file__).resolve().parent / 'results'


def write_csv(path, rows):
    with open(path, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def train(method, seed, total_steps, results, checkpoints):
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)
    policy = Policy()
    policy_opt = torch.optim.Adam(policy.parameters(), lr=CONFIG['policy_lr'])
    if method == 'baseline':
        # fork_rng restores the global stream, so the critic leaves the policy side unchanged.
        with torch.random.fork_rng():
            torch.manual_seed(10_000 + seed)
            value = make_network(8, 1)
        value_opt = torch.optim.Adam(value.parameters(), lr=CONFIG['value_lr'])
    generator = torch.Generator().manual_seed(20_000 + seed)

    start = time.perf_counter()
    initial_eval = evaluate(policy)
    eval_seconds = time.perf_counter() - start

    episodes, updates, steps = [], [], 0
    env = gym.make(CONFIG['env'])
    start = time.perf_counter()
    try:
        while steps < total_steps:
            batch = []
            for _ in range(CONFIG['episodes_per_batch']):
                # Seed the environment once; later resets continue its own random stream.
                obs, u, rewards = run_episode(env, policy, generator,
                                              seed if not episodes else None)
                batch.append((obs, u, reward_to_go(rewards, CONFIG['gamma'])))
                steps += len(rewards)
                episodes.append(dict(method=method, seed=seed, episode=len(episodes) + 1,
                                     steps=steps, length=len(rewards),
                                     episode_return=sum(rewards),
                                     elapsed_s=time.perf_counter() - start))
            obs, u, returns = (torch.cat(x) for x in zip(*batch))

            if method == 'baseline':
                with torch.no_grad():  # predictions from before fitting to this batch
                    weights = returns - value(obs).squeeze(-1)
            else:
                weights = returns
            grad_norm = policy_step(policy, policy_opt, obs, u, weights, len(batch))
            if method == 'baseline':
                fit_value(value, value_opt, obs, returns)

            updates.append(dict(method=method, seed=seed, update=len(updates) + 1, steps=steps,
                                policy_grad_norm=grad_norm,
                                return_mean_square=returns.square().mean().item(),
                                weight_mean_square=weights.square().mean().item(),
                                std_0=policy.std()[0].item(), std_1=policy.std()[1].item()))
    finally:
        env.close()
    train_seconds = time.perf_counter() - start

    start = time.perf_counter()
    final_eval = evaluate(policy)
    eval_seconds += time.perf_counter() - start

    name = f'{method}_seed{seed}'
    results.mkdir(parents=True, exist_ok=True)
    checkpoints.mkdir(parents=True, exist_ok=True)
    write_csv(results / f'{name}_episodes.csv', episodes)
    write_csv(results / f'{name}_updates.csv', updates)
    (results / f'{name}_eval.json').write_text(json.dumps(dict(
        method=method, seed=seed, training_steps=steps, policy_updates=len(updates),
        initial_returns=initial_eval, final_returns=final_eval,
        train_seconds=train_seconds, eval_seconds=eval_seconds), indent=2))
    torch.save(policy.state_dict(), checkpoints / f'{name}.pt')
    print(f'{name}: eval {np.mean(initial_eval):.1f} -> {np.mean(final_eval):.1f} '
          f'(+- {np.std(final_eval, ddof=1):.1f}), train {train_seconds:.0f}s', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--method', choices=METHODS)
    parser.add_argument('--seed', type=int)
    parser.add_argument('--pilot', action='store_true',
                        help='20,000-step debug run (seed 100), saved under build/hw04/pilot')
    args = parser.parse_args()
    torch.set_num_threads(CONFIG['torch_threads'])

    methods = [args.method] if args.method else METHODS
    if args.pilot:
        pilot = ROOT / 'build' / 'hw04' / 'pilot'
        for method in methods:
            train(method, 100, 20_000, pilot, pilot)
        return

    RESULTS.mkdir(exist_ok=True)
    system = dict(platform=platform.platform(), processor=platform.processor(),
                  python=platform.python_version(), torch=torch.__version__,
                  gymnasium=gym.__version__, mujoco=mujoco.__version__, numpy=np.__version__)
    (RESULTS / 'config.json').write_text(json.dumps(
        dict(config=CONFIG, training_seeds=[0, 1, 2], system=system), indent=2))
    for seed in ([args.seed] if args.seed is not None else [0, 1, 2]):
        for method in methods:
            train(method, seed, CONFIG['total_steps'], RESULTS, CHECKPOINTS)


if __name__ == '__main__':
    main()
