---
title: "HW4: Policy Gradients in Swimmer"
---

# HW4: Policy Gradients in Swimmer

**Draft: see the [verification record](environment/VERIFICATION.md) before distribution.**

## What you will learn

Implement vanilla **REINFORCE** and **REINFORCE with baseline / actor–critic**,
as taught in class. The focus is understanding and implementing both algorithms,
explaining their differences, and comparing their behavior. Do not assume that
the method with a learned baseline always performs better.

This is a small continuous-control task designed for short experiments with
small networks on a CPU. A GPU is optional and is not needed. Network-size and
hyperparameter tuning are not the focus of this homework. No ROS, Gazebo, or
ready-made RL algorithm is needed.

Complete [installation and the environment demo](environment/README.md) first.
Create your own training implementation in `my_solution/`. The supplied examples
demonstrate simulator interaction and basic PyTorch usage; neither implements an
RL algorithm. Use the Week 9 lectures, including *Policy gradients to actor–critic:
essentials*, for the algorithm definitions.

## The Swimmer environment

`Swimmer-v5` is a MuJoCo physics simulation of a three-segment articulated swimmer
in a fluid-like environment. Its task is to move forward along positive X.
Two controlled joints connect its segments. Learning coordinated motion is the
agent's task; the simulator computes motion from its torques and physical model.
Your homework goal is to implement and understand learning, not hand-design a gait.

The default observation is an eight-element vector:

| Index | Meaning |
| --- | --- |
| 0 | Orientation angle of the front segment |
| 1, 2 | Angles of the two articulated joints |
| 3, 4 | Front-tip linear velocities along X and Y |
| 5 | Angular velocity of the front segment |
| 6, 7 | Angular velocities of the two joints |

Angles are in radians; linear/angular velocities are in metres per second and
radians per second. Absolute X/Y positions are excluded from the observation.
Do not add values from `info` to the policy input. Read shapes from the environment
rather than assuming a different MuJoCo environment has the same interface.

The action is two joint torques, each bounded by `[-1, 1]`. The default reward is
forward velocity minus a small control cost:

$$r_t = v_{x,t} - 10^{-4}\|a_t\|_2^2.$$

Forward velocity is displacement over one environment step; the default step
covers 0.04 simulated seconds. Backward movement gives a negative forward term.
Reward is not distance to a target, a survival bonus, or a binary success flag.
Reset applies small random perturbations to generalized positions and velocities.

Use `gymnasium.make("Swimmer-v5")` with all defaults. An episode lasts at most
1,000 steps. In this environment the default end is **truncation** by the time
limit, rather than task termination. Termination means the environment reaches a
terminal state; truncation means an external limit ends the rollout. Handle both.
For this homework, the finite 1,000-step episode defines the training horizon:
stop at either flag, include its final reward, and do not bootstrap beyond it.
This convention differs from learning an infinite-horizon value at a time limit.

The API is an interaction loop:

1. `reset(seed=...)` returns the initial observation and an information dictionary.
2. Choose an action from your policy using the current observation.
3. `step(action)` returns the next observation, reward, `terminated`, `truncated`,
   and `info` (diagnostics such as position and reward components).
4. Continue until either end flag is true; reset before stepping again.
5. Close the environment when finished.

The [official Swimmer documentation](https://gymnasium.farama.org/environments/mujoco/swimmer/)
explains the physical model, observation components, rewards, and defaults.
[Gymnasium basic usage](https://gymnasium.farama.org/introduction/basic_usage/)
explains the API and spaces.

## Neural networks and PyTorch

Neural-network design is not the main focus of this homework. Small, simple
networks, such as those in the provided example, are sufficient. You do not need
to spend substantial time choosing network architectures or tuning their
hyperparameters. Focus on correctly implementing REINFORCE and REINFORCE with
baseline / actor–critic, understanding their differences, and interpreting your
results.

You may be new to neural networks or PyTorch. Here a network is a function
approximator: it maps the observation to outputs using learned weights and biases.
Hidden layers with nonlinear activations let it represent more than a linear
mapping. The policy network supplies parameters for your action distribution;
the value network predicts one number for each observation.

PyTorch represents batches of observations as tensors. Its `torch.nn` module
provides network layers, autograd computes gradients of a scalar loss, and an
optimizer updates the learned parameters. You still define the RL objectives
and implement the algorithms yourself.

Run the commented [neural-network example](my_solution/nn_example.py) after setup:

```bash
python assignments/hw04/my_solution/nn_example.py
```

It demonstrates separate networks, batched forward passes, and a generic
optimizer step using **synthetic regression targets**. It does not train a
swimmer or supply the RL objectives. Its two policy outputs are raw network
outputs, not complete stochastic actions.

For background, use the official [PyTorch Quickstart](https://docs.pytorch.org/tutorials/beginner/basics/quickstart_tutorial.html),
[Build the Neural Network](https://docs.pytorch.org/tutorials/beginner/basics/buildmodel_tutorial.html),
and [Optimizing Model Parameters](https://docs.pytorch.org/tutorials/beginner/basics/optimization_tutorial.html)
tutorials. The [distributions documentation](https://docs.pytorch.org/docs/stable/distributions.html)
covers stochastic sampling and log probabilities. Keep the package versions from
the setup guide; the tutorials are background reading.

### Suggested starting settings

These small settings were used in the instructor's tested solution. You may use
them as defaults rather than searching for a larger network or tuning extensively.

| Component | Suggested starting setting |
| --- | --- |
| Policy network | 8 inputs, two hidden layers of 32 units with `Tanh`, 2 outputs |
| Separate value network | 8 inputs, two hidden layers of 32 units with `Tanh`, 1 output |
| Optimizers | Separate Adam optimizers; policy learning rate 0.003, value learning rate 0.01 |
| Numerical safeguard | Gradient-norm clipping at 10 for both networks |
| Policy initialization | Zero biases; multiply initial output-layer weights by 0.01 |
| If using a diagonal Gaussian policy | Initial learned log standard deviations of -0.5; clamp to `[-5, 1]` before exponentiation |

The two policy outputs can represent Gaussian means; you must also define the
sampling distribution and respect action bounds. Document your choices and hold
policy settings fixed across both methods and seeds. Assessment focuses on the
algorithms and your explanation, not architecture searches or hyperparameter tuning.

## Part A: Vanilla REINFORCE

Implement episodic REINFORCE with reward-to-go as taught in class. Use a neural
network stochastic policy suitable for Swimmer's bounded continuous actions.
Your probability model and joint action log probabilities must agree with how
actions are sampled and executed. Explain your design in the report.

Follow the finite-horizon and batching requirements below: complete episodes,
discount 1, and one policy update per batch of ten fresh episodes. Average summed
episode losses over the batch; returns must not cross episode boundaries. Do not
reuse a batch for later policy updates.

## Part B: REINFORCE with baseline / actor–critic

Implement REINFORCE with baseline / actor–critic, as taught in class. Introduce
an additional function approximator—a separate neural network—to estimate the
state-value function. This learned value estimate serves as the baseline.
Compare the two methods and explain their differences.

For this homework, use complete-episode Monte Carlo returns for value fitting,
with a separate optimizer and 20 value-gradient updates per collected batch.
The policy update must use baseline predictions from before fitting to that
batch, and must not train the value network. Average value MSE over collected
transitions. Do not use TD targets, bootstrapping, GAE, replay buffers, PPO, or SAC
in the required comparison.

## Library rules

Allowed: Gymnasium and MuJoCo for simulation; NumPy; PyTorch neural-network layers,
autograd, optimizers, distributions and transforms; Matplotlib; standard Python
and ordinary logging utilities. You may use these building blocks, not a library
implementation of an RL algorithm.

Not allowed: Stable-Baselines3, RLlib, copied CleanRL algorithms, TorchRL training
algorithms, pretrained policies, or copied complete REINFORCE implementations.
Implement trajectory collection, discounted returns, losses, optimization,
evaluation, and comparison yourself. Attribute external conceptual references.

## Required experiment protocol

| Setting | Requirement |
| --- | --- |
| Environment | Default `Swimmer-v5`, unchanged reward and observations |
| Training seeds | 0, 1, 2 for each method |
| Budget | 500,000 training steps per method per seed (six runs) |
| Episodes | Default 1,000-step limit; ten fresh episodes per policy update |
| Discount | 1 (finite-horizon undiscounted objective) |
| Compute | CPU is sufficient; GPU optional; rendering disabled during training |
| Baseline fitting | Separate network/optimizer; 20 Monte Carlo MSE updates per batch |

Choose a small policy architecture and policy optimizer settings, then hold them
fixed across methods and seeds. Use the same hardware/device for both methods
and all seeds, and disclose it with the runtime measurements. For a given seed,
both methods must begin with identical policy parameters. Initializing the extra
value network must not change
the initial policy or consume the policy-sampling random stream. Seed Python,
NumPy, PyTorch, environment resets and any distribution sampling you use;
document the scheme. Equal seeds do not make later trajectories identical after
policies diverge. Use the same reset sequence across methods for a given seed.

The budget gives 500 training episodes and 50 policy updates per run.
No reward shaping, return/advantage normalization, or entropy bonuses in the
required comparison. Do not tune one method on the final evaluation seeds.
Disclose optimizer settings, value-network settings, action distribution,
initialization, and any numerical safeguards such as gradient clipping; use the
same policy safeguards for both methods. Pilot/debug runs must be identified and
excluded from required-run plots. Report unsuccessful seeds, not only your best.

### Evaluation

Evaluate every policy before training and after its final update. Use a separate
environment, ten episodes each, with reset seeds **30000–30009**. Sample stochastic
actions and use reproducible evaluation randomness separate from training.
Keep the same evaluation sampling seed scheme across methods and initial/final
checks. Disable gradients and parameter updates; evaluation must not advance the
training environment or its random-number state. Evaluation steps do not count
toward the training budget. Use the final checkpoint, not the best test-selected
checkpoint. Optional deterministic evaluation must be labeled separately.

For each episode report **undiscounted return**, the sum of its rewards rather
than an average of reward-to-go values or advantages. Compute each trained
policy's ten-episode mean and sample standard deviation. Then compare the three
seed-level means, reporting their mean and
sample standard deviation. Three seeds offer limited evidence; do not present
standard-deviation bands as confidence intervals or claim statistical certainty.

### Learning curves and runtime

Log raw training episode return, cumulative environment steps, episode length,
seed, method, and elapsed time. Retain the raw logs used to generate your figures.
A training curve includes exploration and changing policies; report final
evaluation separately.

### Results, visuals, and comparison

Include meaningful visuals and graphs in your report that communicate your final
results and support a comparison of REINFORCE and REINFORCE with baseline /
actor–critic. Choose the number, types, and layouts yourself. No particular figure
design or table format is required.

Your presentation must provide evidence for both methods and all three training
seeds. Report initial and final evaluation means and sample standard deviations
for each method/seed, each method's across-seed mean and sample standard deviation
of the seed-level evaluation means, and measured runtime. You may present these
numerical summaries in text, visuals, or tables.

Use readable labels, units where relevant, legends, and captions that explain
what is measured. Distinguish training observations from final evaluation.
Explain any aggregation, error bars, or shaded bands, including whether
variability is across episodes or training seeds. Disclose smoothing windows and
apply them consistently; retain the raw logs. If comparing learning over training
steps, align across-seed statistics at matching step counts. Standard deviations
are not confidence intervals.

Discuss what the evidence says about learning behavior, final performance, and
the role of the learned value baseline. Include unsuccessful runs and limitations;
the baseline need not outperform vanilla REINFORCE.

Record CPU model, GPU/device if used, package versions, thread settings, and total
training/evaluation wall time. The budget is deliberately short; limited or noisy
improvement is possible and is not a reason to conceal a run or change the budget.
Runtime measurements in the verification record demonstrate CPU feasibility,
not a guarantee for every laptop.

## What to submit

Keep your source and report under `assignments/hw04/my_solution/`:

- Training/evaluation/plotting code and reproducible commands from the repository root.
- Configuration and lightweight raw logs for all six required runs.
- Final results and numerical evaluation summaries for both methods and all seeds.
- A detailed report integrating meaningful visuals and graphs with a discussion
  of the two algorithms, their differences, and your results. Explain the policy,
  returns, bounded actions, value approximation, network and optimizer settings,
  initialization, randomness, fairness, runtime, variability, failures, and
  limitations. Justify design decisions and any changes, and distinguish
  observations from your interpretation. There is no fixed page count; make the
  report complete and readable. Label optional experiments and protocol deviations
  separately and disclose them explicitly.
- A README explaining how to run setup checks, training, evaluation, visual/report
  generation, and your own trained-policy viewer for both methods from the
  repository root. Include setup-demo results and explain how to reproduce or
  obtain the final checkpoints.

### Live demonstration

Prepare your own checkpoint viewer and demonstrate **both methods live**. For
each method, choose and identify one training seed and load its **final**
checkpoint. Render the swimmer without learning or retraining. Have commands
ready to run from the repository root, and be ready to explain your code and
observed behavior. Keep evidence for all three seeds per method in your figures,
logs, and report; the live demonstration does not replace formal evaluation.
A recording may supplement the required live demonstration.

Save large checkpoints and temporary output under ignored root `build/hw04/`.
Export the required small figures/logs into your submission directory. Document
how checkpoints can be reproduced. Do not commit a virtual environment or caches.
Follow the [course submission process](../../README.md#submitting-an-assignment).
Use a PR title containing all submitting students' names, for example:

```text
HW04 — Firstname Lastname, Firstname Lastname
```

Pushing alone does not submit the assignment. Include report and demonstration links, and attend the
live defense with every group member.

## Assessment and self-check

There is **no minimum reward required to pass**, and the baseline is not required
to outperform vanilla REINFORCE.
Assessment covers implementation correctness, fair/reproducible experiments,
clear evidence, and your explanation. Deadlines and weights are announced separately.

For context, in the instructor's tested configuration, final ten-episode mean
returns ranged approximately **83–146 for REINFORCE** and **111–177 with the
learned baseline**, across three training seeds. All six policies showed sustained
forward swimming. These results illustrate what is achievable under the required
protocol; they are not guaranteed scores or grading thresholds.

Learning curves may fluctuate substantially. Lower returns should prompt checks
of action probabilities, returns, gradients, initialization, and baseline fitting.
Report unsuccessful runs and explain your evidence honestly; do not hide a seed
or tune on the final evaluation seeds to match the instructor's results.

Before submitting, check return indexing and final rewards; verify policy gradients
are finite and nonzero; ensure the policy loss cannot update baseline parameters;
check bounded actions and consistent densities; confirm evaluation changes no
parameters or training randomness; confirm all methods receive equal budgets.
Be ready to explain poor results as carefully as successful ones.
