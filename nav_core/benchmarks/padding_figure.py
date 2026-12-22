"""Illustrate the Burger padding and matched M5 decisions, using measured substep margins."""
import argparse
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

from benchmarks.swept_report import load_rows
from nav_core.robots import load_profile
from nav_core.safety.scene import import_corner, load_v0, REPO_ROOT


def plot(folder, out):
    p = load_profile('burger')
    settings = import_corner().window_defaults(load_v0(REPO_ROOT/p.base_value))
    scale = 100*p.units.length
    half = (settings['reach']+settings['extra'])*scale
    inset = half-settings['edge']*scale
    cases = load_rows(folder/'changed.jsonl')
    fig, (ax, right) = plt.subplots(1, 2, figsize=(10.8, 4.4), gridspec_kw={'width_ratios': [1., 1.4]})
    ink, green, blue, red = '#203549', '#006d65', '#365fac', '#af452b'
    for r, color, edge in [(half, '#e0e7ee', ink), (half-2*settings['dx']*scale, '#f8e6c6', '#cc9755'),
                            (inset, '#d6eeea', green)]:
        ax.add_patch(Rectangle((-r, -r), 2*r, 2*r, fc=color, ec=edge, lw=1.2))
    ax.set(xlim=(-38, 38), ylim=(-38, 38), aspect='equal')
    ax.set_xticks([-35, -23, 0, 23, 35])
    ax.set_yticks([-35, -23, 0, 23, 35])
    ax.tick_params(length=0, colors=ink)
    ax.text(0, 28.1, 'PDE padding', ha='center', va='center', color='#704816', weight='bold')
    ax.text(0, 8, 'Usable region', ha='center', color=green, weight='bold')
    ax.text(0, 2, f'{2*inset:g} × {2*inset:g} cm', ha='center', color=green)
    ax.annotate('', (half, -6), (inset, -6), arrowprops=dict(arrowstyle='<->', color=ink))
    ax.text((half+inset)/2, -11, f'{half-inset:g} cm', ha='center', color=ink, fontsize=9)
    ax.plot([-31, -17], [-15, -15], 'o-', ms=4, color=red)
    ax.text(-15, -16.5, 'Entry', color=red, fontsize=9)
    ax.set_title('A    Burger window  (cm)', loc='left', weight='bold', color=ink, pad=10)
    ax.set_xlabel('Grey rim = two frozen grid layers', labelpad=9, color=ink, fontsize=9)
    right.set_title('B    First change after both extensions', loc='left', weight='bold', color=ink, pad=10)
    for y, key in enumerate(['116', '108', '002']):
        r = cases['burger_test_'+key]
        m = r['M5']
        for offset, field, color, label in [(.13, 'm4_next', blue, 'M4 action'), (-.13, 'm5_next', green, 'M5 action')]:
            value = m[field]-m['target']
            right.barh(y+offset, value, height=.19, color=color, label=label if y == 0 else None)
            right.text(value+(.034 if value >= 0 else -.034), y+offset, f'{value:+.3f}',
                       color=color, ha='right' if value < 0 else 'left', va='center', fontsize=9,
                       bbox=dict(fc='white', ec='none', pad=1))
    right.axvline(0, lw=1, color=ink)
    right.set(xlim=(-2.25, .64), ylim=(-.5, 2.55), yticks=[0, 1, 2], yticklabels=['116', '108', '002'])
    right.set_xlabel('M5 successor margin minus strict target  (mm)', labelpad=8, color=ink)
    right.legend(loc='upper left', frameon=False, fontsize=9)
    right.tick_params(length=0, colors=ink)
    for a in (ax, right):
        a.spines[:].set_visible(False)
    fig.tight_layout(pad=1.6)
    fig.savefig(out, dpi=150)
    plt.close(fig)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('root', type=Path)
    ap.add_argument('out', type=Path)
    args = ap.parse_args()
    plot(args.root, args.out)
