"""Measure the second seam in the fixed-heading section of Burger 002."""
import argparse
import json
from pathlib import Path

import numpy as np

from benchmarks.window_section import section


def plot(folder, out):
    import matplotlib.pyplot as plt
    cases = json.loads((folder/'scenarios.json').read_text())['cases']
    r = section(folder, cases[2], compare=True)
    x = r['offsets']
    i = np.argmax(abs(np.diff(r['smooth'])))
    print('V0 switch, left and right (mm)')
    for key in ('offsets', 'smooth', 'both'):
        print(key, r[key][i:i+2])
    fig, axes = plt.subplots(1, 2, figsize=(10, 3.9))
    for ax, (lo, hi), title in zip(axes, [(-138, -99), (-85, 40)],
                                    ['Primitive table limit', 'Local window entry']):
        cut = (x >= lo) & (x <= hi)
        for key, color, style, label in [('hard', '#b24a2b', '--', 'Original M5'),
                                          ('smooth', '#375e9a', ':', 'Window only'),
                                          ('both', '#007265', '-', 'Both extensions')]:
            ax.plot(x[cut], r[key][cut], style, color=color, label=label, lw=2.4)
        ax.axvline((x[i]+x[i+1])/2 if lo < -100 else 0, lw=.8, color='#607788')
        ax.set_title(title, loc='left', weight='bold')
        ax.set(xlim=(lo, hi), xlabel='Position relative to window entry (mm)')
        ax.spines[['top','right']].set_visible(False)
        ax.grid(axis='y', alpha=.18)
    axes[0].set_ylabel('HJ margin (mm)')
    fig.legend(*axes[0].get_legend_handles_labels(), loc='lower center', ncol=3, frameon=False)
    fig.tight_layout(rect=(0, .10, 1, 1))
    fig.savefig(out, dpi=155)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    plot(args.root/'burger', args.out)
