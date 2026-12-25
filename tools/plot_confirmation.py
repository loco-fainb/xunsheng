"""Plot per-window posterior checks from complete trials using their recorded gates."""

import argparse
import json
from pathlib import Path

from matplotlib import pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch


def read_rows(batch):
    """Keep the original matrix order and include every task-level failure."""
    summary = json.loads((batch / 'summary.json').read_text())
    if not summary['execution_complete']:
        raise ValueError('incomplete batch')
    for row in summary['trials']:
        attempt = f"attempt-{row['attempt_count']:02d}"
        folder = batch / 'trials' / row['trial_id'] / attempt
        with (folder / 'events.jsonl').open() as stream:
            events = [json.loads(line) for line in stream]
        yield row, events


def draw(batch, output):
    """Show the robot-neighbourhood threshold and actual paired windows."""
    rows = list(read_rows(batch))
    limit = max(events[0]['deadline_s'] for _, events in rows)
    colors = ['#758aa6', '#ce631c', '#038462', '#e4edf6']
    fig, axes = plt.subplots(len(rows), 1, figsize=(12, 1.9 * len(rows) + 1.25),
                             sharex=True, squeeze=False)
    for ax, (row, events) in zip(axes[:, 0], rows):
        settings = events[0]['confirmation']
        if not settings.get('require_robot_posterior'):
            raise ValueError('robot posterior missing from the confirmation rule')
        threshold = settings['posterior_threshold']
        start = next(e['stamp_ns'] for e in events if e['event'] == 'start')
        terminal = next(e for e in events if e['event'] == 'terminal')
        end = (terminal['stamp_ns'] - start) / 1e9
        actions = {}
        groups = [([], []) for _ in range(3)]
        for e in events:
            time_s = (e['stamp_ns'] - start) / 1e9
            if e['event'] == 'execution' and e['action'] == 'NAVIGATE':
                key = e['decision_id']
                if e['status'] == 1:
                    actions[key] = time_s
                elif e['status'] in (2, 3, 4) and key in actions:
                    ax.axvspan(actions.pop(key), min(time_s, end), color=colors[3])
            if e['event'] != 'window' or not e['eligible']:
                continue
            gate = e['gate']
            group = 2 if gate['streak'] else int(gate.get('viewpoint_ready', False))
            groups[group][0].append(time_s)
            groups[group][1].append(gate['robot_posterior'])
        for index, (times, values) in enumerate(groups):
            ax.scatter(times, values, c=colors[index], s=15 if not index else 32, zorder=3)
        ax.axhline(threshold, color='#465263', linewidth=0.9, linestyle='--')
        ax.axvline(end, color='#334155', linewidth=1)
        ax.set_xlim(-0.4, limit + 0.4)
        ax.set_ylim(-0.05, 1.05)
        ax.set_yticks([0, threshold, 1])
        ax.set_title(f"{row['seed']}    {row['strategy']}", loc='left', fontsize=11)
        ax.set_title(f"{terminal['status']}    {end:.2f} s", loc='right', fontsize=10)
        ax.spines[['top', 'right', 'left']].set_visible(False)
        ax.tick_params(length=0, pad=5)
    axes[-1, 0].set_xlabel('Simulation time (s)')
    fig.supylabel('Posterior mass near robot', fontsize=11)
    labels = ['Listening window', 'Paired bearings', 'All gates passed']
    handles = [Line2D([], [], marker='o', color=c, linestyle='', label=name)
               for c, name in zip(colors, labels)]
    handles.extend([
        Patch(color=colors[3], label='Navigating'),
        Line2D([], [], color='#465263', linestyle='--', label='Required posterior'),
    ])
    fig.legend(handles=handles, loc='upper center', ncol=5, frameon=False)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    fig.savefig(output, dpi=150)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batch', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    draw(args.batch, args.output)
