"""One-sided HJ margin at the first entry intervention on two Burger trajectories."""
import argparse
from copy import copy
import json
from pathlib import Path

import numpy as np

from benchmarks.window_boundary import audit
from nav_core.safety.witness import arc_step


def section(folder, case, compare=False):
    result = {}

    def observe(g, scene, z, nominal, tick, k, event):
        if result or not (event['entry'] and event['actual']['fail'] and not event['without_entry']['fail']):
            return
        def sample(dt):
            points = np.repeat(z[None], np.size(dt), axis=0)
            arc_step(points, np.full(len(points), nominal[0]), dt)
            return points

        times = np.linspace(0, g.sub_dt, 501)
        states = sample(times)
        masks = [w.covers(states) for w in scene.corners]
        moving = [i for i, m in enumerate(masks) if np.any(m != m[0])]
        if len(moving) != 1 or np.count_nonzero(np.diff(masks[moving[0]])) != 1:
            raise ValueError('expected one window entering along the nominal arc')
        j = moving[0]
        win = scene.corners[j].solve()
        if masks[j][0] or not masks[j][-1]:
            raise ValueError('expected entry')
        other = copy(scene)
        other.corners = [w.solve() for i, w in enumerate(scene.corners) if i != j and masks[i].any()]
        lo, hi = 0., g.sub_dt
        for _ in range(45):
            mid = (lo + hi)/2
            if win.covers(sample(mid))[0]:
                hi = mid
            else:
                lo = mid
        points = np.vstack((states, sample(hi)))
        scale = 1000*g.units.length
        base = other.hj_margin(points)*scale
        local = win.grid_values(points)*scale/np.sqrt(g.v0.alpha)
        corrected = np.minimum(base, local)
        result.update(case=case['id'], t=tick*g.profile.ctrl_dt + k*g.sub_dt, edge_ms=hi*1000,
                      jump_mm=base[-1]-corrected[-1], left_mm=base[-1], right_mm=corrected[-1],
                      times=times*1000, raw=base[:-1], full=corrected[:-1], mask=masks[j],
                      target=(1-g.gamma)*base[0])
        if compare:
            combined = copy(scene)
            combined.corners = [w.solve() for w in scene.corners]
            # Hold heading and y fixed, sample normal to the entry edge.
            delta = points[-1, :2] - win.grid.center
            axis = int(np.argmax(np.abs(delta)))
            offsets = np.linspace(-1.15*win.edge, .35*win.edge, 1501)
            line = np.repeat(points[-1:], len(offsets), axis=0)
            line[:, axis] -= np.sign(delta[axis])*offsets
            hard = combined.hj_margin(line)*scale
            combined.window_extension = True
            smooth = combined.hj_margin(line)*scale
            if np.any(smooth > hard+1e-8):
                raise ValueError('extension raised a margin')
            start, end = combined.hj_margin(states[[0,-1]])*scale
            combined.primitive_extension = True
            both = combined.hj_margin(line)*scale
            result.update(offsets=offsets*scale, hard=hard, smooth=smooth, both=both, start_mm=start, end_mm=end,
                          extended_slack_mm=end-(1-g.gamma)*start)

    audit(folder, case, observe)
    return result


def plot(folder, out, compare=False):
    import matplotlib.pyplot as plt
    cases = json.loads((folder/'scenarios.json').read_text())['cases']
    fig, axes = plt.subplots(1, 2, figsize=(10, 3.9), sharex=True)
    for ax, idx in zip(axes, [2, 30]):
        r = section(folder, cases[idx], compare)
        print({k:round(float(v), 4) for k, v in r.items() if np.isscalar(v) and k != 'case'})
        if compare:
            ax.axvspan(0, r['offsets'][-1], color='#e5f3f0')
            ax.plot(r['offsets'], r['hard'], '--', lw=2, color='#ba5128', label='Original hard switch')
            ax.plot(r['offsets'], r['smooth'], lw=2, color='#006c67', label='Continuous extension')
            ax.axvline(0, lw=.9, color='#59758b', label='Usable boundary')
            ax.set_title(f"Burger {idx:03d}    /    t = {r['t']:.2f} s", loc='left', weight='bold')
            ax.set(xlim=(r['offsets'][0], r['offsets'][-1]), xlabel='Position relative to boundary (mm)')
            ax.spines[['top','right']].set_visible(False)
            ax.grid(axis='y', alpha=.18)
            continue
        t, edge = r['times'], r['edge_ms']
        ax.axvspan(edge, 50, color='#e5f3f0')
        ax.plot(t, r['raw'], '--', color='#59758b', lw=1.6, label='Without entering window')
        ax.axhline(r['target'], color='#c17a21', lw=1.6, ls=':', label='Strict CBF target')
        ax.plot(t, np.where(r['mask'], r['full'], r['raw']), color='#006c67', lw=2.4,
                label='Published margin')
        ax.annotate(f"−{r['jump_mm']:.1f} mm", (edge, (r['left_mm']+r['right_mm'])/2),
                    xytext=(8 if edge < 32 else -8, 0), textcoords='offset points',
                    ha='left' if edge < 32 else 'right', va='center', weight='bold', color='#004e49')
        ax.set_title(f"Burger {idx:03d}    /    t = {r['t']:.2f} s", loc='left', weight='bold')
        ax.set(xlim=(0, 50), ylim=(0, np.ceil(r['raw'].max()/20)*20), xlabel='Time along nominal arc (ms)')
        ax.spines[['top','right']].set_visible(False)
        ax.grid(axis='y', alpha=.18)
    axes[0].set_ylabel('HJ margin (mm)')
    fig.legend(*axes[0].get_legend_handles_labels(), loc='lower center', ncol=3, frameon=False)
    fig.tight_layout(rect=(0, .10, 1, 1))
    fig.savefig(out, dpi=170)
    plt.close(fig)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('root', type=Path)
    ap.add_argument('out', type=Path)
    ap.add_argument('--compare', action='store_true', help='plot fixed-heading spatial sections')
    args = ap.parse_args()
    plot(args.root/'burger', args.out, args.compare)
