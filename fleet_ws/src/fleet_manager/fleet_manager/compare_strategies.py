"""Compare allocation strategies from metrics run directories and plot the results.

Each run directory (written by fleet_manager or offline_benchmark) contains a
``summary.json``. Runs are grouped by strategy and averaged::

    ros2 run fleet_manager compare_strategies --root ~/.ros/fleet_benchmark --out results
"""

from __future__ import annotations

import argparse
import csv
import glob
import json
import os
import statistics
from typing import Dict, List, Optional, Sequence

METRICS = [
    ('tasks_completed', 'Tasks completed', '', True),
    ('throughput_per_min', 'Throughput', 'tasks/min', True),
    ('mean_completion_time_s', 'Mean completion time', 's', False),
    ('distance_per_task_m', 'Distance per task', 'm', False),
    ('mean_idle_time_s', 'Mean idle time / robot', 's', False),
    ('conflicts', 'Traffic conflicts', '', False),
]
ORDER = ['greedy', 'hungarian', 'auction']


def load_runs(paths: Sequence[str]) -> Dict[str, List[dict]]:
    """Load ``summary.json`` from each run directory, grouped by strategy."""
    runs: Dict[str, List[dict]] = {}
    for path in paths:
        summary_path = os.path.join(path, 'summary.json')
        if not os.path.isfile(summary_path):
            continue
        with open(summary_path, 'r', encoding='utf-8') as handle:
            data = json.load(handle)
        runs.setdefault(data['strategy'], []).append(data)
    return runs


def aggregate(runs: Dict[str, List[dict]]) -> Dict[str, Dict[str, Optional[float]]]:
    """Return mean (and std) of every metric for each strategy."""
    table: Dict[str, Dict[str, Optional[float]]] = {}
    for strategy, items in runs.items():
        row: Dict[str, Optional[float]] = {'runs': len(items)}
        for key, *_ in METRICS:
            values = [float(i[key]) for i in items if i.get(key) is not None]
            row[key] = statistics.mean(values) if values else None
            row[key + '_std'] = statistics.pstdev(values) if len(values) > 1 else 0.0
        table[strategy] = row
    return table


def markdown_table(table: Dict[str, Dict[str, Optional[float]]]) -> str:
    """Render the aggregated results as a Markdown table."""
    strategies = [s for s in ORDER if s in table] + sorted(set(table) - set(ORDER))
    header = '| Strategy | Runs | ' + ' | '.join(
        f'{label}{f" ({unit})" if unit else ""}' for _, label, unit, _ in METRICS) + ' |'
    sep = '|' + '---|' * (len(METRICS) + 2)
    lines = [header, sep]
    for s in strategies:
        cells = []
        for key, _, _, _ in METRICS:
            v = table[s][key]
            cells.append('n/a' if v is None else f'{v:.2f}')
        lines.append(f'| {s} | {int(table[s]["runs"])} | ' + ' | '.join(cells) + ' |')
    return '\n'.join(lines)


def plot(table: Dict[str, Dict[str, Optional[float]]], out_png: str) -> None:
    """Save a 2x3 grid of bar charts comparing the strategies."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    strategies = [s for s in ORDER if s in table] + sorted(set(table) - set(ORDER))
    colors = {'greedy': '#4C78A8', 'hungarian': '#F58518', 'auction': '#54A24B'}
    fig, axes = plt.subplots(2, 3, figsize=(13, 7))
    for ax, (key, label, unit, higher_better) in zip(axes.flat, METRICS):
        values = [table[s][key] or 0.0 for s in strategies]
        errors = [table[s][key + '_std'] or 0.0 for s in strategies]
        bars = ax.bar(strategies, values, yerr=errors, capsize=4,
                      color=[colors.get(s, '#999999') for s in strategies])
        ax.set_title(f"{label} ({'higher' if higher_better else 'lower'} is better)", fontsize=10)
        ax.set_ylabel(unit)
        ax.spines[['top', 'right']].set_visible(False)
        ax.grid(axis='y', alpha=0.3)
        for bar, value, err in zip(bars, values, errors):
            text = f'{value:.2f}' if abs(value) < 10 else f'{value:.1f}'
            ax.annotate(text, (bar.get_x() + bar.get_width() / 2, bar.get_height() + err),
                        ha='center', va='bottom', fontsize=9, xytext=(0, 2),
                        textcoords='offset points')
    fig.suptitle('multi_robot_fleet - allocation strategy comparison', fontsize=13)
    fig.tight_layout()
    os.makedirs(os.path.dirname(os.path.abspath(out_png)), exist_ok=True)
    fig.savefig(out_png, dpi=130)
    plt.close(fig)


def completion_histogram(paths: Sequence[str], out_png: str) -> None:
    """Save a box plot of per-task completion time for each strategy."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    times: Dict[str, List[float]] = {}
    for path in paths:
        tasks_csv = os.path.join(path, 'tasks.csv')
        if not os.path.isfile(tasks_csv):
            continue
        with open(tasks_csv, newline='', encoding='utf-8') as handle:
            for row in csv.DictReader(handle):
                if row['status'] == 'completed':
                    times.setdefault(row['strategy'], []).append(float(row['completion_time_s']))
    if not times:
        return
    strategies = [s for s in ORDER if s in times] + sorted(set(times) - set(ORDER))
    fig, ax = plt.subplots(figsize=(7, 4))
    ax.boxplot([times[s] for s in strategies], labels=strategies, showfliers=False)
    ax.set_ylabel('task completion time (s)')
    ax.set_title('Distribution of task completion time')
    ax.grid(axis='y', alpha=0.3)
    fig.tight_layout()
    fig.savefig(out_png, dpi=130)
    plt.close(fig)


def main(argv: Optional[Sequence[str]] = None) -> None:
    """CLI entry point."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('runs', nargs='*', help='run directories (default: all under --root)')
    parser.add_argument('--root', default=os.path.expanduser('~/.ros/fleet_benchmark'))
    parser.add_argument('--out', default='results')
    args = parser.parse_args(argv)
    paths = args.runs or sorted(glob.glob(os.path.join(os.path.expanduser(args.root), '*')))
    runs = load_runs(paths)
    if not runs:
        raise SystemExit(f'no runs with summary.json found in {paths or args.root}')
    table = aggregate(runs)
    os.makedirs(args.out, exist_ok=True)
    plot(table, os.path.join(args.out, 'strategy_comparison.png'))
    completion_histogram(paths, os.path.join(args.out, 'completion_time_boxplot.png'))
    md = markdown_table(table)
    with open(os.path.join(args.out, 'results.md'), 'w', encoding='utf-8') as handle:
        handle.write(md + '\n')
    print(md)
    print(f'\nplots and table written to {os.path.abspath(args.out)}')


if __name__ == '__main__':
    main()
