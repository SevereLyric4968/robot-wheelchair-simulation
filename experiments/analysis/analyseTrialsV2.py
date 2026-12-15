#!/usr/bin/env python3
"""Report-ready figures from the validated wheelchair master results CSV."""

import argparse
import csv
import math
from collections import defaultdict
from pathlib import Path
from statistics import mean, stdev

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

CONFIGS = ('DMP', 'AMP', 'ADW', 'AMA')
SCENARIOS = ('S1', 'S2', 'S3')
COLORS = {
    'DMP': '#2474A8',
    'AMP': '#E68A28',
    'ADW': '#258C56',
    'AMA': '#C3484A',
    'ADW_T1': '#5698A2',
    'ADW_T2': '#8A65A8',
}
LABELS = {
    'DMP': 'Dijkstra + MPPI',
    'AMP': 'A* + MPPI',
    'ADW': 'A* + DWB',
    'AMA': 'A* + adaptive MPPI',
}
SCENARIO_NAMES = {'S1': 'S1 · Open room', 'S2': 'S2 · Doorway', 'S3': 'S3 · Multi-room'}


def numeric(row, key):
    value = row.get(key, '')
    if value is None or value == '':
        return None
    try:
        result = float(value)
        return result if math.isfinite(result) else None
    except (TypeError, ValueError):
        return None


def loadRows(path):
    with path.open(newline='', encoding='utf-8') as file:
        rows = list(csv.DictReader(file))
    needed = {'config', 'scenario', 'repetition', 'state', 'success', 'timeSimS',
              'distanceM', 'minClearanceM', 'safetyScore', 'recoveries', 'meanSpeedLimitMps'}
    missing = needed - set(rows[0]) if rows else needed
    if missing:
        raise ValueError(f'Missing CSV columns: {", ".join(sorted(missing))}')
    if len(rows) != 42:
        raise ValueError(f'Expected 42 formal trials, found {len(rows)}. Run the V1 audit first.')
    return rows


def group(rows, config, scenario):
    return sorted((r for r in rows if r['config'] == config and r['scenario'] == scenario),
                  key=lambda r: int(r['repetition']))


def values(rows, config, scenario, metric, successfulOnly=False):
    result = []
    for row in group(rows, config, scenario):
        if successfulOnly and row['state'] != 'SUCCEEDED':
            continue
        val = numeric(row, metric)
        if val is not None:
            result.append((int(row['repetition']), val))
    return result


def drawGroup(ax, x, observations, color, marker='o', label=None):
    if not observations:
        return
    offsets = {1: -0.09, 2: 0.0, 3: 0.09}
    ys = [y for _, y in observations]
    for rep, val in observations:
        ax.scatter(x + offsets.get(rep, 0), val, s=49, color=color, marker=marker,
                   edgecolor='white', linewidth=0.65, alpha=0.95, zorder=4)
    avg = mean(ys)
    deviation = stdev(ys) if len(ys) > 1 else 0
    ax.errorbar(x, avg, yerr=deviation, color='#1F2937', fmt='_', markersize=16,
                markeredgewidth=2.6, elinewidth=1.5, capsize=5, zorder=5,
                label=label)


def decorateAxis(ax, ylabel=None):
    ax.spines[['top', 'right']].set_visible(False)
    ax.grid(axis='y', color='#D9DEE5', lw=0.8, alpha=0.9)
    ax.set_axisbelow(True)
    if ylabel:
        ax.set_ylabel(ylabel)


def saveFigure(fig, output, name):
    fig.savefig(output / f'{name}.png', dpi=240, bbox_inches='tight', facecolor='white')
    fig.savefig(output / f'{name}.pdf', bbox_inches='tight', facecolor='white')
    plt.close(fig)
    print(f'  {name}.png / .pdf')


def primaryPlot(rows, output, metric, title, ylabel, filename, successfulOnly=False,
                figureNote=None, integerAxis=False):
    fig, axs = plt.subplots(1, 3, figsize=(14.2, 4.7), sharey=False)
    for idx, scenario in enumerate(SCENARIOS):
        ax = axs[idx]
        for x, config in enumerate(CONFIGS):
            obs = values(rows, config, scenario, metric, successfulOnly)
            drawGroup(ax, x, obs, COLORS[config])
            if successfulOnly and len(obs) < 3:
                ax.text(x, 0.97, f'n={len(obs)}', color=COLORS[config], fontsize=9,
                        transform=ax.get_xaxis_transform(), ha='center', va='top', fontweight='bold')
        ax.set_title(SCENARIO_NAMES[scenario], fontweight='semibold')
        ax.set_xticks(range(4), ('DMP', 'AMP', 'ADW', 'AMA'))
        decorateAxis(ax, ylabel if idx == 0 else None)
        if integerAxis:
            from matplotlib.ticker import MaxNLocator
            ax.yaxis.set_major_locator(MaxNLocator(integer=True))
        if metric == 'safetyScore':
            ax.set_ylim(0, 100)
    fig.suptitle(title, fontsize=15, fontweight='semibold', y=1.02)
    fig.text(0.5, -0.015, figureNote or 'Dots: individual repetitions (R01–R03); black marker: mean ± 1 SD.',
             ha='center', va='top', fontsize=9, color='#4C5563')
    fig.tight_layout(w_pad=2.1)
    saveFigure(fig, output, filename)


def successPlot(rows, output):
    fig, ax = plt.subplots(figsize=(8.3, 4.1))
    matrix = np.array([[sum(r['state'] == 'SUCCEEDED' for r in group(rows, c, s))
                        for s in SCENARIOS] for c in CONFIGS])
    ax.imshow(matrix, cmap='RdYlGn', vmin=0, vmax=3, aspect='auto')
    ax.set_xticks(range(3), ('Open room', 'Doorway', 'Multi-room'))
    ax.set_yticks(range(4), CONFIGS)
    ax.set_title('Successful navigation trials by configuration', fontsize=15, pad=16)
    for i in range(4):
        for j in range(3):
            count = int(matrix[i, j])
            ax.text(j, i, f'{count}/3', ha='center', va='center', fontsize=17,
                    fontweight='semibold', color='#20342C')
    for edge in np.arange(-0.5, 4, 1):
        ax.axhline(edge, color='white', linewidth=3)
    for edge in np.arange(-0.5, 3, 1):
        ax.axvline(edge, color='white', linewidth=3)
    fig.text(0.5, -0.02, 'All 36 primary attempts included. ADW S3 R02 aborted in a doorway.',
             ha='center', fontsize=9, color='#4C5563')
    fig.tight_layout()
    saveFigure(fig, output, '01_success_counts')


def adaptivePlot(rows, output):
    specs = [
        ('timeSimS', 'Navigation time (s)', True),
        ('minClearanceM', 'Minimum LiDAR clearance (m)', False),
        ('safetyScore', 'Mean safety proxy score', False),
        ('recoveries', 'Reported recoveries', False),
    ]
    fig, axs = plt.subplots(2, 2, figsize=(11.4, 7.5))
    for ax, (metric, title, onlySuccess) in zip(axs.flat, specs):
        for x, scenario in enumerate(SCENARIOS):
            for config, delta in (('AMP', -0.17), ('AMA', 0.17)):
                drawGroup(ax, x + delta, values(rows, config, scenario, metric, onlySuccess),
                          COLORS[config])
        ax.set_xticks(range(3), ('S1', 'S2', 'S3'))
        ax.set_title(title, fontsize=12)
        decorateAxis(ax)
        if metric == 'recoveries':
            from matplotlib.ticker import MaxNLocator
            ax.yaxis.set_major_locator(MaxNLocator(integer=True))
        if metric == 'safetyScore':
            ax.set_ylim(0, 100)
    from matplotlib.lines import Line2D
    legend = [Line2D([0], [0], marker='o', ls='', color=COLORS[c], markersize=8,
                     label=LABELS[c]) for c in ('AMP', 'AMA')]
    fig.legend(handles=legend, loc='upper center', bbox_to_anchor=(0.5, 1.01), ncol=2,
               frameon=False)
    fig.suptitle('Fixed versus adaptive MPPI', y=1.075, fontsize=16)
    fig.text(0.5, -0.012, 'Dots: individual trials; black marker: mean ± 1 SD. Safety score depends partly on speed.',
             ha='center', fontsize=9, color='#4C5563')
    fig.tight_layout(h_pad=2.3, w_pad=2.0)
    saveFigure(fig, output, '07_adaptive_comparison')


def horizonPlot(rows, output):
    horizons = (('ADW_T1', 1.0), ('ADW', 1.5), ('ADW_T2', 2.0))
    specs = [('minClearanceM', 'Minimum LiDAR clearance (m)'),
             ('timeSimS', 'Navigation time (s)'),
             ('distanceM', 'Travelled distance (m)')]
    fig, axs = plt.subplots(1, 3, figsize=(13.8, 4.4))
    for ax, (metric, title) in zip(axs, specs):
        for config, horizon in horizons:
            obs = values(rows, config, 'S2', metric, successfulOnly=True)
            drawGroup(ax, horizon, obs, COLORS[config])
        ax.set_xticks((1.0, 1.5, 2.0), ('1.0 s', '1.5 s', '2.0 s'))
        ax.set_xlim(0.72, 2.28)
        ax.set_title(title, fontsize=11)
        decorateAxis(ax)
    fig.suptitle('DWB prediction-horizon sensitivity · S2 doorway', fontsize=15, y=1.01)
    fig.text(0.5, -0.015, 'Three successful trials per horizon. Dots: repetitions; black marker: mean ± 1 SD.',
             ha='center', fontsize=9, color='#4C5563')
    fig.tight_layout(w_pad=1.8)
    saveFigure(fig, output, '08_dwb_horizon_sensitivity')


def adaptiveLimits(rows, output):
    fig, ax = plt.subplots(figsize=(8.8, 4.9))
    for x, scenario in enumerate(SCENARIOS):
        drawGroup(ax, x, values(rows, 'AMA', scenario, 'meanSpeedLimitMps'), COLORS['AMA'])
    ax.axhline(0.2, color='#333333', lw=1.5, ls='--', label='Fixed MPPI maximum speed: 0.20 m/s')
    ax.set_xticks(range(3), ('S1 · Open', 'S2 · Doorway', 'S3 · Multi-room'))
    ax.set_ylim(0, 0.225)
    ax.set_title('Adaptive MPPI · mean speed-limit command by scenario', fontsize=14)
    ax.set_ylabel('Mean published speed cap (m/s)')
    decorateAxis(ax)
    ax.legend(loc='lower left', frameon=False, fontsize=9)
    fig.text(0.5, -0.015, 'This is the published speed limit, not the measured robot velocity.',
             ha='center', fontsize=9, color='#4C5563')
    fig.tight_layout()
    saveFigure(fig, output, '09_adaptive_speed_limits')


def main():
    parser = argparse.ArgumentParser(description='Plot validated wheelchair trials (V2)')
    workspace = Path(__file__).resolve().parents[2]
    parser.add_argument('--input', type=Path, default=workspace / 'results/analysis/master_results.csv')
    parser.add_argument('--output', type=Path, default=workspace / 'results/analysis/figures_v2')
    args = parser.parse_args()
    if not args.input.exists():
        parser.error(f'Cannot find {args.input}. Use --input /path/to/master_results.csv')
    args.output.mkdir(parents=True, exist_ok=True)
    rows = loadRows(args.input)
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10,
                         'axes.labelsize': 10, 'pdf.fonttype': 42})
    print(f'Loaded {len(rows)} formal trials; generating figures in {args.output}')
    successPlot(rows, args.output)
    primaryPlot(rows, args.output, 'timeSimS', 'Navigation completion time', 'Simulation seconds',
                '02_navigation_time', True,
                'Successful navigation only. DWB S3: n=2; failed navigation omitted from completion-time means.')
    primaryPlot(rows, args.output, 'distanceM', 'Travelled distance to goal', 'Distance (m)',
                '03_travel_distance', True,
                'Successful navigation only. DWB S3: n=2; distances from the aborted run excluded.')
    primaryPlot(rows, args.output, 'minClearanceM', 'Minimum LiDAR-derived clearance', 'Clearance (m)',
                '04_minimum_clearance')
    primaryPlot(rows, args.output, 'safetyScore', 'Mean model-based safety proxy score', 'Score (0–100)',
                '05_safety_proxy', figureNote='Includes successful and aborted attempts; the score incorporates speed and is not validated collision risk.')
    primaryPlot(rows, args.output, 'recoveries', 'Reported Nav2 recoveries per attempt', 'Count',
                '06_recoveries', integerAxis=True,
                figureNote='All navigation attempts included. Dots show actual integer counts; mean ± 1 SD shown in black.')
    adaptivePlot(rows, args.output)
    horizonPlot(rows, args.output)
    adaptiveLimits(rows, args.output)
    print('Done: 9 figures, each saved as PNG and vector PDF (18 files).')


if __name__ == '__main__':
    main()