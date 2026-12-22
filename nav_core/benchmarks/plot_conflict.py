"""Plot paired progress and all sub-step command changes for a scenario."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def plot(folder, case, method):
    fig, axes = plt.subplots(3, 1, figsize=(10, 6.5), sharex=True, layout='constrained')
    for key, color in [('M0', '#425777'), (method, '#bc4d20')]:
        path = folder/'trajectories'/f'{case}_{key}.json'
        log = json.loads(path.read_text())['decisions']
        if not log:
            raise ValueError(f'{key} had no control decisions')
        t = np.array([r['t'] for r in log])
        axes[0].plot(t, [r['goal_m'] for r in log], color=color, label=key, lw=2)
    axes[0].set_title(f'{case}   /   MPPI alone (M0) and {method}', loc='left', weight='bold')
    axes[0].legend(frameon=False, ncol=2)
    axes[0].set_ylabel('Distance to goal (m)')
    # Plot the actual sequence of sub-step commands, including modifications after step one.
    u = np.array([r['commands'] for r in log])
    dt = np.median(np.diff(t)) if len(t) > 1 else 0
    times = (t[:, None] + dt * np.arange(u.shape[1]) / u.shape[1]).ravel()
    axes[1].step(t, [r['nominal'][0] for r in log], where='post', label='MPPI proposal', color='#425777')
    axes[1].step(times, u[:, :, 0].ravel(), where='post', label='Filtered', color='#bc4d20', lw=1)
    axes[1].set_ylabel('Acceleration (m/s²)' if u.shape[2] == 2 else 'Turn rate (rad/s)')
    axes[1].legend(frameon=False, ncol=2, loc='upper right', bbox_to_anchor=(1, 1.24))
    axes[2].plot(t, [r['deviation'] for r in log], color='#187864', lw=1)
    axes[2].set_ylabel('Normalized deviation')
    axes[2].set_xlabel('Simulation time (s)')
    for ax in axes:
        ax.grid(alpha=0.18)
        ax.spines[['top', 'right']].set_visible(False)
        ax.margins(x=0)
    fig.savefig(folder/f'{case}_{method}.png', dpi=130)
    plt.close(fig)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('folder', type=Path)
    ap.add_argument('case')
    ap.add_argument('method')
    args = ap.parse_args()
    plot(args.folder, args.case, args.method)
