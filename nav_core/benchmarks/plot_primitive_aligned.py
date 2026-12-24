"""Actual-V0 aligned prototype: zero sets plus ordering diagnostics."""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle

OUT = Path('benchmarks/results/experiment_a/primitive_aligned')
METHOD, REF, GEOMETRY = '#8d329e', '#186a86', '#d56b1c'


def main():
    rows = []
    for path in sorted(OUT.glob('*_primitive.json')):
        rows.append(json.loads(path.read_text()))
    summary = []
    for row in rows:
        summary.append({k: row[k] for k in ['robot', 'name', 'boundary', 'transfers', 'parity',
            'initial_roi', 'updated_roi', 'bracket_width_roi', 'lower_bracket_witness_gap', 'seconds']})
    (OUT/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    for robot, label in [('burger', 'Burger'), ('qbot_forward', 'Forward-only QBot')]:
        names = ['single_L1.0', 'parallel', 'orthogonal', 'oblique37']
        if not all((OUT/(robot+'_'+name+'_primitive.npz')).exists() for name in names): continue
        fig, axes = plt.subplots(2, 4, figsize=(16, 8), constrained_layout=True)
        for col, name in enumerate(names):
            prefix = OUT/(robot+'_'+name+'_primitive')
            z = np.load(Path(str(prefix)+'.npz')); r = json.loads(Path(str(prefix)+'.json').read_text())
            x, y, J = z['x'], z['y'], z['J']
            for row, key in enumerate(['U', 'W']):
                ax = axes[row, col]; W = z[key]
                classes = (J < 0).astype(int) + 2*(W < 0).astype(int)
                ax.pcolormesh(x, y, classes.T, shading='nearest', cmap=ListedColormap(['white', '#d9edf5', '#f6dce6', '#d6c6e2']), vmin=0, vmax=3)
                if W.min() <= 0 <= W.max(): ax.contour(x, y, W.T, levels=[0], colors=[METHOD], linewidths=1.6)
                if J.min() <= 0 <= J.max(): ax.contour(x, y, J.T, levels=[0], colors=[REF], linewidths=1.5, linestyles='--')
                for face in r['geometry']:
                    beta = np.deg2rad(face['angle_degrees']); L = face['length']; width = L/(2*np.sqrt(20))
                    R = np.array([[np.cos(beta), -np.sin(beta)], [np.sin(beta), np.cos(beta)]])
                    vertices = np.array([[-L/2, -width], [L/2, -width], [L/2, width], [-L/2, width], [-L/2, -width]]) @ R.T + face['center']
                    ax.plot(vertices[:, 0], vertices[:, 1], color=GEOMETRY, lw=1)
                ax.add_patch(Rectangle((-.6, -.6), 1.2, 1.2, fill=False, ls=':', color='#666666', lw=.8))
                m = r['initial_roi' if row == 0 else 'updated_roi']
                ax.set_title(f"{name.replace('_', ' ')} | {'actual V₀ union' if row == 0 else 'after G update'}", fontsize=10)
                ax.text(.02, .02, f"ROI max(J−W,0)={m['max_lower_gap']:.3g}\nmiss={m['miss']}, extra={m['extra']} (all states)",
                        transform=ax.transAxes, fontsize=8, bbox=dict(facecolor='white', alpha=.85, edgecolor='none'))
                ax.set_aspect('equal'); ax.set_xlim(x[0], x[-1]); ax.set_ylim(y[0], y[-1])
                ax.set_xlabel("anchor x′ [model units]")
                if col == 0: ax.set_ylabel("anchor y′ [model units]")
                if row == 0: ax.text(.02, .98, f"slice θ′={np.rad2deg(float(z['theta'])):.0f}°, v={float(z['speed']):.3f}", transform=ax.transAxes, va='top', fontsize=8)
        handles = [Line2D([0], [0], color=METHOD, label='Method zero contour'),
            Line2D([0], [0], color=REF, ls='--', label='Matched-patch numerical reference J_h'),
            Line2D([0], [0], color=GEOMETRY, label='Represented rectangle boundary'),
            Line2D([0], [0], color='#666666', ls=':', label='Metric ROI')]
        fig.legend(handles=handles, loc='outside lower center', ncol=4, fontsize=9)
        fig.suptitle(label+' — actual exported V₀, native spacing/state axes, frozen primitive boundary\n'
                     'Slice chosen at the largest initial ROI lower-order gap; light blue = reference only, pink = method only, lavender = both', fontsize=12)
        fig.savefig(OUT/(robot+'_aligned.png'), dpi=170)
        plt.close(fig)
    paths = [OUT/(robot+'_oblique37_primitive.npz') for robot in ['burger', 'qbot_forward']]
    if all(p.exists() for p in paths):
        fig, axes = plt.subplots(2, 2, figsize=(10, 8), constrained_layout=True)
        for row, (path, label) in enumerate(zip(paths, ['Burger', 'Forward-only QBot'])):
            z = np.load(path)
            for col, key in enumerate(['U', 'W']):
                ax = axes[row, col]; error = z[key]-z['J']
                im = ax.pcolormesh(z['x'], z['y'], error.T, shading='nearest', cmap='RdBu_r', vmin=-.15, vmax=.15)
                ax.plot(*z['witness_xy'], marker='*', color='black', markersize=10)
                if z['J'].min() <= 0 <= z['J'].max(): ax.contour(z['x'], z['y'], z['J'].T, levels=[0], colors=[REF], linestyles='--')
                ax.add_patch(Rectangle((-.6, -.6), 1.2, 1.2, fill=False, ls=':', color='#666666'))
                ax.set_aspect('equal'); ax.set_title(label+' | '+('initial U−J_h' if col == 0 else 'updated W−J_h'))
                ax.set_xlabel("anchor x′ [model units]"); ax.set_ylabel("anchor y′ [model units]")
        fig.colorbar(im, ax=axes, label='Value difference [model units], color clipped to ±0.15')
        fig.suptitle('37° second face: blue violates lower ordering\nStar: largest initial ROI gap; same slice before/after G')
        fig.savefig(OUT/'ordering_gaps.png', dpi=170); plt.close(fig)


if __name__ == '__main__': main()
