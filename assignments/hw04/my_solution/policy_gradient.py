"""REINFORCE and REINFORCE with a learned baseline: networks, rollouts, losses, evaluation."""
import math

import gymnasium as gym
import numpy as np
import torch
from torch import nn
from torch.distributions import Normal

METHODS = ('reinforce', 'baseline')

CONFIG = dict(
    env='Swimmer-v5', total_steps=500_000, episodes_per_batch=10, gamma=1.0,
    hidden=32, policy_lr=3e-3, value_lr=1e-2, value_updates=20, grad_clip=10.0,
    init_log_std=-0.5, log_std_min=-5.0, log_std_max=1.0, output_init_scale=0.01,
    eval_reset_seeds=list(range(30000, 30010)), eval_sampling_seed_base=40000,
    torch_threads=1, device='cpu',
)


def make_network(n_in, n_out, hidden=CONFIG['hidden']):
    return nn.Sequential(nn.Linear(n_in, hidden), nn.Tanh(),
                         nn.Linear(hidden, hidden), nn.Tanh(),
                         nn.Linear(hidden, n_out))


class Policy(nn.Module):
    """Tanh-squashed diagonal Gaussian: u ~ N(mean(s), std), executed action a = tanh(u)."""

    def __init__(self, n_obs=8, n_act=2):
        super().__init__()
        self.mean = make_network(n_obs, n_act)
        for layer in self.mean:
            if isinstance(layer, nn.Linear):
                nn.init.zeros_(layer.bias)
        with torch.no_grad():
            self.mean[-1].weight.mul_(CONFIG['output_init_scale'])
        self.log_std = nn.Parameter(torch.full((n_act,), CONFIG['init_log_std']))

    def std(self):
        return self.log_std.clamp(CONFIG['log_std_min'], CONFIG['log_std_max']).exp()

    @torch.no_grad()
    def sample(self, obs, generator):
        """Return the pre-squash sample u; the environment executes tanh(u)."""
        mean = self.mean(torch.as_tensor(obs, dtype=torch.float32))
        return mean + self.std() * torch.randn(mean.shape, generator=generator)

    def log_prob(self, obs, u):
        """Joint log density of a = tanh(u), including the change of variables."""
        gaussian = Normal(self.mean(obs), self.std()).log_prob(u)
        # Numerically stable form of log(1 - tanh(u)^2).
        log_jacobian = 2 * (math.log(2) - u - nn.functional.softplus(-2 * u))
        return (gaussian - log_jacobian).sum(-1)


def run_episode(env, policy, generator, reset_seed):
    """Roll out one complete episode; stop at termination or truncation."""
    obs, _ = env.reset(seed=reset_seed)
    observations, samples, rewards = [], [], []
    done = False
    while not done:
        u = policy.sample(obs, generator)
        observations.append(obs)
        samples.append(u)
        obs, reward, terminated, truncated, _ = env.step(torch.tanh(u).numpy())
        rewards.append(float(reward))
        done = terminated or truncated
    return (torch.as_tensor(np.array(observations), dtype=torch.float32),
            torch.stack(samples), rewards)


def reward_to_go(rewards, gamma=1.0):
    """G_t = r_t + gamma * G_{t+1}, with G = 0 after the last step (no bootstrap)."""
    returns, g = np.zeros(len(rewards)), 0.0
    for t in reversed(range(len(rewards))):
        g = rewards[t] + gamma * g
        returns[t] = g
    return torch.as_tensor(returns, dtype=torch.float32)


def policy_step(policy, optimizer, obs, u, weights, n_episodes):
    """One ascent step on (1/N) sum_episodes sum_t log pi(a_t|s_t) * weight_t."""
    loss = -(policy.log_prob(obs, u) * weights.detach()).sum() / n_episodes
    optimizer.zero_grad()
    loss.backward()
    grad_norm = nn.utils.clip_grad_norm_(policy.parameters(), CONFIG['grad_clip'],
                                         error_if_nonfinite=True)
    optimizer.step()
    return grad_norm.item()


def fit_value(value, optimizer, obs, returns):
    """Regress V(s_t) on Monte Carlo returns; the mean is over all transitions."""
    for _ in range(CONFIG['value_updates']):
        loss = nn.functional.mse_loss(value(obs).squeeze(-1), returns)
        optimizer.zero_grad()
        loss.backward()
        nn.utils.clip_grad_norm_(value.parameters(), CONFIG['grad_clip'],
                                 error_if_nonfinite=True)
        optimizer.step()


def evaluate(policy):
    """Undiscounted returns of ten stochastic episodes, isolated from training."""
    env = gym.make(CONFIG['env'])
    try:
        returns = []
        for i, reset_seed in enumerate(CONFIG['eval_reset_seeds']):
            generator = torch.Generator().manual_seed(CONFIG['eval_sampling_seed_base'] + i)
            returns.append(sum(run_episode(env, policy, generator, reset_seed)[2]))
        return returns
    finally:
        env.close()
