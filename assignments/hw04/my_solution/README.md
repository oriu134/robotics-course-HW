# HW4 solution: REINFORCE and REINFORCE with baseline

The full discussion and figures are in [REPORT.md](REPORT.md).
Run all commands from the repository root, on Ubuntu 24.04 (WSL2 works too).

## Setup

Install as described in the [setup guide](../environment/README.md), then in every terminal:

```bash
source .venv/bin/activate
unset PYTHONPATH
```

## Commands

```bash
# Setup checks
python assignments/hw04/my_solution/demo_env.py
python assignments/hw04/my_solution/nn_example.py
python -m pytest -q assignments/hw04/tests

# Checks of our implementation
python -m pytest -q assignments/hw04/my_solution

# Short pilot, saved separately under build/hw04/pilot
python assignments/hw04/my_solution/train.py --pilot

# All six required runs (about 9 minutes on our CPU), or a single one
python assignments/hw04/my_solution/train.py
python assignments/hw04/my_solution/train.py --method baseline --seed 2

# Re-evaluate the final checkpoints and compare with the logs
python assignments/hw04/my_solution/evaluate.py

# Regenerate the figures and results/summary.md from the raw logs
python assignments/hw04/my_solution/plot.py
```

`REPORT.md` is written by hand and includes the generated figures; if you retrain, update
its tables from `results/summary.md`.

## Live demonstration

We show the final checkpoint of training seed 2 for both methods. No learning takes place.
A desktop display is needed. Each episode is 40 simulated seconds; stop with Ctrl+C.

```bash
python assignments/hw04/my_solution/view_policy.py --method reinforce --seed 2
python assignments/hw04/my_solution/view_policy.py --method baseline --seed 2
```

## Checkpoints

Final checkpoints are saved as `build/hw04/checkpoints/<method>_seed<seed>.pt`. That folder
is ignored by Git, so on a fresh clone create them with the training command above. Training
is seeded; small numerical differences are possible on other hardware or package versions.

## Setup-demo results

```text
Observation: Box(-inf, inf, (8,), float64)
Action: Box(-1.0, 1.0, (2,), float32)
Episode 0: steps=1000, return=10.434, terminated=False, truncated=True
Episode 1: steps=1000, return=11.376, terminated=False, truncated=True
PASS: random-action Swimmer interaction; no learning performed
```

The public checks (2) and our own checks (5) pass.

## Files

| File | Purpose |
| --- | --- |
| `policy_gradient.py` | Settings, policy, rollouts, returns, losses, evaluation |
| `train.py` | Training loop for both methods, logging, checkpoints |
| `evaluate.py`, `plot.py`, `view_policy.py` | Re-evaluation, figures and summary, viewer |
| `test_solution.py` | Correctness checks |
| `results/` | `config.json`, raw episode and update logs, evaluation returns, `summary.md` |
| `demo_env.py`, `nn_example.py` | Supplied course examples, unchanged |
