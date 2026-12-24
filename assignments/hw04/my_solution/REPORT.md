# HW4 report: REINFORCE vs. REINFORCE with a learned baseline

**Students:** _fill in names_

## 1. Summary

Both methods were trained on the default `Swimmer-v5` for 500,000 steps with seeds
0, 1 and 2. All six policies learned to swim forward: mean evaluation return rose from
about 3 to 90–177. Averaged over seeds, the final return was **101.3 ± 10.1** for
REINFORCE and **126.4 ± 43.9** with the baseline (mean ± sample std of three seed means).
Most of that gap comes from one seed, so this is not strong evidence that the baseline
is better in general.

## 2. Algorithms

### Returns

The objective is the undiscounted return of a finite 1,000-step episode ($\gamma=1$).
For each episode separately, we compute the reward-to-go

$$G_t = r_t + G_{t+1}, \qquad G_T = 0.$$

An episode ends on `terminated` or `truncated`. Its last reward is included and nothing
is bootstrapped after it. Returns are computed before episodes are concatenated, so they
cannot cross an episode boundary.

### Part A: REINFORCE

After $N=10$ fresh episodes we make one policy update with the loss

$$L_\pi = -\frac{1}{N}\sum_{i=1}^{N}\sum_{t} \log\pi_\theta(a_{i,t}\mid s_{i,t})\,G_{i,t}.$$

The batch is then discarded.

### Part B: REINFORCE with baseline / actor–critic

A second network $V_\phi(s)$ estimates the state value, and the policy weight becomes
$G_t - V_\phi(s_t)$. For every batch, in this order:

1. Predict $V_\phi(s_t)$ without gradients, before fitting to this batch.
2. Make one policy update weighted by $G_t - V_\phi(s_t)$. The weight is detached, so the
   policy loss cannot train the value network.
3. Make 20 full-batch gradient updates of $V_\phi$ on the MSE to $G_t$, averaged over all
   10,000 transitions.

### What is different, and why it is valid

The baseline depends only on the state, so it does not change the expected gradient:

$$\mathbb{E}_{a\sim\pi}\left[\nabla_\theta\log\pi_\theta(a\mid s)\,b(s)\right]
= b(s)\,\nabla_\theta\int\pi_\theta(a\mid s)\,da = 0.$$

It can reduce variance. In vanilla REINFORCE, once the swimmer moves forward nearly all
returns are positive, so nearly every sampled action is reinforced, only by different
amounts. With a baseline, an action is reinforced only if its outcome was better than
predicted for that state.

| | REINFORCE | With baseline |
| --- | --- | --- |
| Policy weight | $G_t$ | $G_t - V_\phi(s_t)$ |
| Networks | policy | policy + value |
| Updates per batch | 1 policy | 1 policy + 20 value |
| Policy target | Monte Carlo | Monte Carlo |

The critic here is only a baseline. It is never used for TD targets or bootstrapping, as
it would be in many other actor–critic methods.

## 3. Design

**Policy and bounded actions.** The network outputs the mean of a diagonal Gaussian with
a learned, state-independent log standard deviation. We sample
$u\sim\mathcal N(\mu_\theta(s),\sigma^2)$ and execute $a=\tanh(u)$, which always lies in
$[-1,1]$. The joint log probability includes the change of variables:

$$\log\pi(a\mid s)=\sum_{j=1}^{2}\left[\log\mathcal N(u_j;\mu_j,\sigma_j)-\log(1-\tanh^2u_j)\right].$$

We chose this over clipping a Gaussian because the density then describes exactly the
action that is executed. We store $u$ to avoid an unstable inverse tanh.

**Settings.** We used the handout's suggested settings and did no hyperparameter search.

| Component | Setting |
| --- | --- |
| Policy network | 8–32–32–2, Tanh |
| Value network (separate) | 8–32–32–1, Tanh, default PyTorch initialization |
| Policy initialization | PyTorch default weights, zero biases, output weights × 0.01 |
| Log std | starts at −0.5, clamped to [−5, 1] |
| Optimizers | separate Adam; policy lr 0.003, value lr 0.01 |
| Gradient-norm clipping | 10, for both networks |
| Normalization, entropy bonus, reward shaping | none |

**Randomness.** For training seed $s$:

| Stream | Seed |
| --- | --- |
| Python, NumPy, PyTorch (policy initialization) | $s$ |
| Training environment | first reset uses $s$; later resets continue the environment's own stream |
| Value-network initialization | $10000+s$, in a forked random state |
| Training action sampling | own generator, $20000+s$ |
| Evaluation resets | 30000–30009 |
| Evaluation action sampling | own generator per episode, 40000–40009 |

**Fairness.** For each seed, both methods have the same initial policy, reset sequence,
action-noise stream, policy settings and budget (500 episodes, 50 policy updates). A test
confirms that their first ten episodes are identical. They diverge after the first update.

**Evaluation.** Each policy is evaluated before training and after the last update, in a
separate environment, with ten stochastic episodes and no gradients. We always use the
final checkpoint.

## 4. Results

### Final evaluation

![Final evaluation](figures/final_evaluation.png)

*Figure 1. Evaluation of the final policies. Bars are means over ten episodes, dots are
individual episodes, and error bars are the sample std across episodes. Red dashes are the
same evaluation before training.*

| Method | Seed | Initial return | Final return | Training (s) | Evaluation (s) |
| --- | --- | --- | --- | --- | --- |
| REINFORCE | 0 | 2.9 ± 12.1 | 104.9 ± 6.9 | 80.9 | 3.6 |
| REINFORCE | 1 | 3.4 ± 11.6 | 89.8 ± 5.5 | 80.4 | 3.2 |
| REINFORCE | 2 | 2.7 ± 11.9 | 109.1 ± 8.6 | 77.6 | 3.1 |
| With baseline | 0 | 2.9 ± 12.1 | 105.0 ± 7.4 | 85.3 | 3.2 |
| With baseline | 1 | 3.4 ± 11.6 | 97.2 ± 13.8 | 81.0 | 3.2 |
| With baseline | 2 | 2.7 ± 11.9 | 176.9 ± 12.0 | 80.6 | 3.1 |

*Mean ± sample std over ten evaluation episodes.*

| Method | Initial, across seeds | Final, across seeds |
| --- | --- | --- |
| REINFORCE | 3.0 ± 0.4 | 101.3 ± 10.1 |
| With baseline | 3.0 ± 0.4 | 126.4 ± 43.9 |

*Mean ± sample std of the three seed-level means. These are not confidence intervals.*

**Observation.** The baseline's final mean was higher by 0.1, 7.4 and 67.8 for seeds 0, 1
and 2. The first two differences are no larger than the episode-to-episode spread.

### Learning during training

![Learning curves](figures/learning_curves.png)

*Figure 2. Training returns, which include exploration noise and a changing policy. Dots
are raw episodes. Lines average the ten episodes of each batch, which share one policy;
there is no other smoothing. Right: mean and sample std across the three seeds at matching
step counts.*

**Observations.**

- The methods are close for the first 100,000–150,000 steps, then the baseline's average
  is higher.
- Baseline seed 2 improves almost throughout and is still rising near the end.
- Baseline seed 1 learns faster than its vanilla counterpart, peaks at about 112 near
  390,000 steps, and then slips to about 94.
- Seed 0 behaves similarly with both methods.
- REINFORCE improves more slowly but its three seeds stay closer together.

### What the baseline did

![Diagnostics](figures/diagnostics.png)

*Figure 3. Left: mean squared policy weight with the baseline, divided by the mean squared
return of the same batch; the dashed line is what vanilla REINFORCE uses. Right: learned
Gaussian standard deviation before the tanh, averaged over the two joints.*

**Observations.** At first the untrained critic does not help: the ratio is about 1, and
it occasionally exceeds 1 when the critic is wrong about a new policy. It then falls to
about 0.25 by the end. The exploration std stays near 0.6 in all runs, so the improvement
comes mainly from changes in the mean action.

**Interpretation.** The critic learned to predict a large part of the return, leaving
smaller weights. This fits the timing in Figure 2, where the baseline's average pulls ahead
only after the critic becomes useful, although seed 0 gained nothing from it. Also, weight size is only a proxy. We did not measure
the variance of the gradient itself, so we cannot claim it as the proven cause.

## 5. Variability, failures and limitations

- **No failed seeds.** All runs reached a positive return well above the initial policy,
  with no non-finite values. The weakest was REINFORCE seed 1 (89.8). Baseline seed 1
  lost some performance late in training, and we report its final checkpoint, not its best.
- **Three seeds are few.** The baseline had the higher mean but also the larger spread
  between seeds. Lower-variance gradients within a run do not guarantee similar results
  between runs, because small early differences can lead to different gaits.
- **Clipping was always active.** The raw policy-gradient norm was above 350 at every
  update, so the limit of 10 always applied. The updates therefore used the gradient's
  direction but not its size. This is the same for both methods, but it means the
  baseline's smaller weights did not act as a smaller learning rate. Clipping also makes
  the update differ from the exact REINFORCE gradient step.
- **The critic does not see time.** With a finite horizon, the true value depends on the
  remaining steps, but the observation has no clock. The same state can have a high return
  early and a low one late, which limits how accurate the critic can be. The baseline is
  still valid, since it depends only on the state.
- **Short budget.** Some curves were still rising at 500,000 steps, so these results do
  not show the final performance of either method.

## 6. Runtime and hardware

AMD Ryzen 9 5950X CPU, no GPU, one PyTorch thread, runs executed one after another.
Ubuntu 24.04 under WSL2 on Windows; Python 3.12.3, PyTorch 2.10.0+cpu, Gymnasium 1.2.3,
MuJoCo 3.15.0, NumPy 2.2.6. Total training time was 486 s and evaluation 19 s. The mean
per run was 79.6 s for REINFORCE and 82.3 s with the baseline, so the critic added about
3%. Simulation dominates the time.

## 7. Verification and protocol

`test_solution.py` checks return indexing and the final reward, bounded actions and their
density against PyTorch's own `TanhTransform`, finite nonzero policy gradients, that a
policy update leaves the value network unchanged, that evaluation is repeatable and
changes neither the parameters nor the global random state, and that both methods start
identically. `evaluate.py` reproduced all six logged final evaluations from the saved
checkpoints.

**Pilot run.** One 20,000-step debug run per method with seed 100 was used only to check
the code. It is stored under `build/hw04/pilot` and is not in any figure or table.

**Protocol deviations:** none. No optional experiments were run.

## 8. Conclusion

Both algorithms learned forward swimming within the budget. Subtracting a learned value
kept the same expected gradient while making the policy weights much smaller, at almost no
extra runtime. In our runs the baseline was equal or better for every seed, but clearly
better only for seed 2. More seeds would be needed to claim a reliable advantage.

## References

- Course Week 9 lectures, *Policy gradients to actor–critic: essentials*.
- R. J. Williams, "Simple statistical gradient-following algorithms for connectionist
  reinforcement learning", *Machine Learning*, 1992.
- R. S. Sutton and A. G. Barto, *Reinforcement Learning: An Introduction*, 2nd ed.,
  chapter 13.
- Gymnasium Swimmer and PyTorch distributions documentation.
