"""Correctness checks from the handout's self-check list."""
import copy
import sys
from pathlib import Path

import torch
from torch.distributions import Normal, TransformedDistribution
from torch.distributions.transforms import TanhTransform

sys.path.insert(0, str(Path(__file__).resolve().parent))
import train as training
from policy_gradient import (CONFIG, Policy, evaluate, make_network, policy_step,
                             reward_to_go)


def test_reward_to_go_indexing():
    assert reward_to_go([1.0, 2.0, 3.0]).tolist() == [6.0, 5.0, 3.0]
    assert reward_to_go([1.0, 2.0, 4.0], gamma=0.5).tolist() == [3.0, 4.0, 4.0]


def test_log_prob_matches_executed_bounded_action():
    policy, obs = Policy(), torch.randn(50, 8)
    u = policy.sample(obs, torch.Generator().manual_seed(0))
    action = torch.tanh(u)
    assert (action.abs() <= 1).all()
    reference = TransformedDistribution(Normal(policy.mean(obs), policy.std()), TanhTransform())
    torch.testing.assert_close(policy.log_prob(obs, u), reference.log_prob(action).sum(-1),
                               atol=1e-3, rtol=1e-3)


def test_policy_step_updates_policy_but_not_value():
    policy, value, obs = Policy(), make_network(8, 1), torch.randn(20, 8)
    before_policy, before_value = copy.deepcopy((policy.state_dict(), value.state_dict()))
    u = policy.sample(obs, torch.Generator().manual_seed(0))
    # Deliberately pass weights with a graph attached: policy_step must detach them.
    weights = torch.randn(20) - value(obs).squeeze(-1)
    norm = policy_step(policy, torch.optim.Adam(policy.parameters()), obs, u, weights, 2)
    assert 0 < norm < float('inf')
    assert all(p.grad is None for p in value.parameters())
    assert all(torch.equal(before_value[k], v) for k, v in value.state_dict().items())
    assert any(not torch.equal(before_policy[k], v) for k, v in policy.state_dict().items())


def test_evaluation_is_repeatable_and_isolated():
    policy = Policy()
    before, rng = copy.deepcopy(policy.state_dict()), torch.get_rng_state()
    assert evaluate(policy) == evaluate(policy)
    assert torch.equal(rng, torch.get_rng_state())
    assert all(torch.equal(before[k], v) for k, v in policy.state_dict().items())


def test_methods_share_initial_policy_and_first_batch(tmp_path):
    """Same seed: identical first ten episodes, so init, resets and sampling all match."""
    one_batch = 1000 * CONFIG['episodes_per_batch']
    first = []
    for method in ('reinforce', 'baseline'):
        training.train(method, 7, one_batch, tmp_path, tmp_path)
        lines = (tmp_path / f'{method}_seed7_episodes.csv').read_text().splitlines()[1:]
        first.append([line.split(',')[2:6] for line in lines])
    assert len(first[0]) == 10 and first[0] == first[1]
