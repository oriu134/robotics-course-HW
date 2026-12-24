"""Re-evaluate the six final checkpoints and compare with the logged results.

    python assignments/hw04/my_solution/evaluate.py
"""
import json

import numpy as np
import torch

from policy_gradient import CONFIG, METHODS, Policy, evaluate
from train import CHECKPOINTS, RESULTS


def main():
    torch.set_num_threads(CONFIG['torch_threads'])
    for method in METHODS:
        for seed in (0, 1, 2):
            name = f'{method}_seed{seed}'
            policy = Policy()
            policy.load_state_dict(torch.load(CHECKPOINTS / f'{name}.pt', weights_only=True))
            returns = evaluate(policy)
            logged = json.loads((RESULTS / f'{name}_eval.json').read_text())['final_returns']
            print(f'{name}: mean={np.mean(returns):.2f}, sample std={np.std(returns, ddof=1):.2f}, '
                  f'matches log: {np.allclose(returns, logged)}')


if __name__ == '__main__':
    main()
