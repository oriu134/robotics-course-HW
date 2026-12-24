"""Build figures and the numerical summary from the raw logs of the six required runs.

    python assignments/hw04/my_solution/plot.py
"""
import json

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from policy_gradient import METHODS
from train import RESULTS

SEEDS = (0, 1, 2)
LABELS = {'reinforce': 'REINFORCE', 'baseline': 'REINFORCE + baseline'}
COLORS = {'reinforce': 'tab:blue', 'baseline': 'tab:orange'}
FIGURES = RESULTS.parent / 'figures'


def load(method, seed, kind):
    return np.genfromtxt(RESULTS / f'{method}_seed{seed}_{kind}.csv', delimiter=',',
                         names=True, dtype=None, encoding='utf-8')


def save(fig, name):
    fig.tight_layout()
    fig.savefig(FIGURES / name, dpi=150)
    plt.close(fig)


def mean_std(x):
    return f'{np.mean(x):.1f} ± {np.std(x, ddof=1):.1f}'


def learning_curves():
    """Batch means (ten episodes sharing one policy), at matching step counts."""
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.3), sharey=True)
    for ax, method in zip(axes, METHODS):
        for seed in SEEDS:
            log = load(method, seed, 'episodes')
            line, = ax.plot(log['steps'][9::10] / 1e3,
                            log['episode_return'].reshape(-1, 10).mean(1), label=f'seed {seed}')
            ax.scatter(log['steps'] / 1e3, log['episode_return'], s=4, alpha=.25,
                       color=line.get_color())
        ax.set_title(f'{LABELS[method]}: each seed')
    for method in METHODS:
        logs = [load(method, seed, 'episodes') for seed in SEEDS]
        curves = np.stack([log['episode_return'].reshape(-1, 10).mean(1) for log in logs])
        steps = logs[0]['steps'][9::10] / 1e3
        mean, std = curves.mean(0), curves.std(0, ddof=1)
        axes[2].plot(steps, mean, color=COLORS[method], label=LABELS[method])
        axes[2].fill_between(steps, mean - std, mean + std, color=COLORS[method], alpha=.2)
    axes[2].set_title('Mean ± sample std across 3 seeds')
    for ax in axes:
        ax.set_xlabel('Training environment steps (thousands)')
        ax.grid(alpha=.3)
        ax.legend()
    axes[0].set_ylabel('Training episode return')
    save(fig, 'learning_curves.png')


def final_evaluation(evals):
    fig, ax = plt.subplots(figsize=(8, 4.3))
    for offset, method in ((-.2, 'reinforce'), (.2, 'baseline')):
        for seed in SEEDS:
            y = evals[method, seed]['final_returns']
            ax.bar(seed + offset, np.mean(y), .36, yerr=np.std(y, ddof=1), capsize=4,
                   color=COLORS[method], alpha=.6, label=LABELS[method] if seed == 0 else None)
            ax.scatter(np.full(10, seed + offset), y, s=10, color='black', zorder=3)
            ax.hlines(np.mean(evals[method, seed]['initial_returns']), seed + offset - .18,
                      seed + offset + .18, color='red', linestyle='--', zorder=4,
                      label='Before training (mean)' if (method, seed) == ('baseline', 0) else None)
    ax.set_xticks(SEEDS, [f'training seed {s}' for s in SEEDS])
    ax.set_ylabel('Evaluation episode return')
    ax.set_title('Final-policy evaluation, 10 stochastic episodes')
    ax.grid(axis='y', alpha=.3)
    ax.legend()
    save(fig, 'final_evaluation.png')


def diagnostics():
    """Size of the policy-gradient weights, and the learned exploration noise."""
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    for seed in SEEDS:
        log = load('baseline', seed, 'updates')
        axes[0].plot(log['steps'] / 1e3, log['weight_mean_square'] / log['return_mean_square'],
                     label=f'seed {seed}')
        for method in METHODS:
            log = load(method, seed, 'updates')
            axes[1].plot(log['steps'] / 1e3, (log['std_0'] + log['std_1']) / 2,
                         color=COLORS[method], label=LABELS[method] if seed == 0 else None)
    axes[0].axhline(1, color='black', linestyle='--', label='no baseline')
    axes[0].set_ylim(bottom=0)
    axes[0].set_ylabel('mean (G − V)² / mean G²')
    axes[0].set_title('Baseline method: relative weight size')
    axes[1].set_ylabel('Gaussian std (mean of 2 joints)')
    axes[1].set_title('Learned exploration noise, each seed')
    for ax in axes:
        ax.set_xlabel('Training environment steps (thousands)')
        ax.grid(alpha=.3)
        ax.legend()
    save(fig, 'diagnostics.png')


def summary(evals):
    lines = ['| Method | Seed | Initial eval return | Final eval return | Train time (s) | Eval time (s) |',
             '| --- | --- | --- | --- | --- | --- |']
    for (method, seed), e in evals.items():
        lines.append(f'| {LABELS[method]} | {seed} | {mean_std(e["initial_returns"])} | '
                     f'{mean_std(e["final_returns"])} | {e["train_seconds"]:.1f} | '
                     f'{e["eval_seconds"]:.1f} |')
    lines += ['', 'Values are mean ± sample std over ten evaluation episodes.', '',
              '| Method | Initial, across seeds | Final, across seeds | Mean train time (s) |',
              '| --- | --- | --- | --- |']
    for method in METHODS:
        runs = [evals[method, s] for s in SEEDS]
        lines.append(f'| {LABELS[method]} | '
                     f'{mean_std([np.mean(e["initial_returns"]) for e in runs])} | '
                     f'{mean_std([np.mean(e["final_returns"]) for e in runs])} | '
                     f'{np.mean([e["train_seconds"] for e in runs]):.1f} |')
    lines += ['', 'Values are mean ± sample std of the three seed-level means.', '',
              f'Total: training {sum(e["train_seconds"] for e in evals.values()):.0f} s, '
              f'evaluation {sum(e["eval_seconds"] for e in evals.values()):.0f} s.']
    (RESULTS / 'summary.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')


def main():
    FIGURES.mkdir(exist_ok=True)
    evals = {(m, s): json.loads((RESULTS / f'{m}_seed{s}_eval.json').read_text())
             for m in METHODS for s in SEEDS}
    learning_curves()
    final_evaluation(evals)
    diagnostics()
    summary(evals)
    print(f'Wrote {FIGURES} and {RESULTS / "summary.md"}')


if __name__ == '__main__':
    main()
