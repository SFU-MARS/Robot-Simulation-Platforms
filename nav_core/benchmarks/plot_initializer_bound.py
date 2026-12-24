"""Figures and compact summary for cached-primitive initializer bounds."""
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

OUT = Path('benchmarks/results/experiment_a/primitive_initializer_bound')
ROBOTS = ['burger', 'qbot_forward']
NAMES = ['Burger', 'Forward-only QBot']
PURPLE, TEAL, ORANGE = '#8d329e', '#186a86', '#d56b1c'


def main():
    records = [json.loads(p.read_text()) for p in sorted(OUT.glob('*.json'))
               if p.name != 'summary.json']
    records = [r for r in records if 'hybrids' in r]
    (OUT / 'summary.json').write_text(json.dumps([dict(
        robot=r['robot'], case=r['name'], source=r['source'], hybrids=r['hybrids'],
        final_bound=r['bounds'][-1], final_update=r['bounded_union_update'],
        reference_bracket=r['bracket_width']) for r in records], indent=2) + '\n')
    rs = [next(r for r in records if r['robot'] == robot and r['name'] == 'oblique37')
          for robot in ROBOTS]

    fig, axes = plt.subplots(1, 2, figsize=(12, 4.8), constrained_layout=True)
    labels = ['Both cached', 'Only anchor\nreplaced by direct',
              'Only oblique face\nreplaced by direct', 'Both direct']
    for ax, r, name in zip(axes, rs, NAMES):
        values = [r['hybrids'][key]['max_lower_gap'] for key in ['00', '10', '01', '11']]
        ax.bar(range(4), values, color=[PURPLE, PURPLE, ORANGE, TEAL], bottom=1e-17)
        for i, y in enumerate(values):
            ax.text(i, max(y, 1e-16)*2, f'{y:.3g}', ha='center', fontsize=10)
        ax.set_yscale('log'); ax.set_ylim(1e-16, 3)
        ax.set_xticks(range(4), labels, fontsize=9); ax.set_title(name + ' | 37° second face')
        ax.set_ylabel('max(J_h − initializer, 0) [model value]'); ax.grid(axis='y', alpha=.15)
    fig.suptitle('The oblique cached face accounts for the large lower-order violation\n'
                 'Same joint boundary, terminal, target grid and operator; full interior')
    fig.savefig(OUT / 'hybrid_diagnosis.png', dpi=170); plt.close(fig)

    fig, axes = plt.subplots(2, 4, figsize=(16, 8), constrained_layout=True)
    for row, (robot, r, name) in enumerate(zip(ROBOTS, rs, NAMES)):
        z = np.load(OUT / (robot + '_oblique37.npz'))
        ix, iy = r['witness']['index'][:2]
        quantities = [z['U']-z['J'], z['D']-z['J'], z['B']-z['U'], z['updated']-z['J']]
        for col, (ax, value) in enumerate(zip(axes[row], quantities)):
            im = ax.pcolormesh(z['x'], z['y'], value.T, shading='nearest',
                              cmap='YlOrBr' if col == 2 else 'RdBu_r',
                              vmin=0 if col == 2 else -.15, vmax=.15)
            # Contours refer to the field itself, not to its plotted error.
            ax.contour(z['x'], z['y'], z['J'].T, levels=[0], colors=[TEAL], linewidths=1.2, linestyles='--')
            field = z[['U', 'D', 'B', 'updated'][col]]
            ax.contour(z['x'], z['y'], field.T, levels=[0], colors=[PURPLE], linewidths=1)
            ax.plot(z['x'][ix], z['y'][iy], '*', color='black', markersize=9)
            ax.set_aspect('equal'); ax.set_xlabel("anchor x′ [model units]")
            ax.set_ylabel("anchor y′ [model units]")
            ax.set_title(name + '\n' + ['Cached union − J_h', 'Direct union − J_h',
                         'Reference-free bound − cached union', 'Updated bound − J_h'][col], fontsize=9)
            if col == 3:
                ax.text(.02, .04, f"Full-interior max error: {r['bounded_union_update']['error']['max_abs']:.3g}",
                        transform=ax.transAxes, fontsize=8)
            fig.colorbar(im, ax=ax, shrink=.7, label='Correction' if col == 2 else 'Signed error (clipped)')
        axes[row, 0].text(.02, .96, f"θ={np.rad2deg(z['theta']):.0f}°, v={float(z['speed']):.3g}",
                         transform=axes[row, 0].transAxes, va='top', fontsize=9)
    fig.legend(handles=[Line2D([], [], color=PURPLE, label='Displayed field: V = 0'),
                        Line2D([], [], color=TEAL, ls='--', label='Matched numerical reference: J_h = 0'),
                        Line2D([], [], color='black', marker='*', ls='', label='Worst initial ordering witness')],
               loc='outside lower center', ncol=3, fontsize=9)
    fig.suptitle('37° pairs: diagnosis → reference-free envelope → full descending update\n'
                 'Blue = below J_h; orange panel = nonnegative correction. An initializer bound is not a safety certificate.', fontsize=12)
    fig.savefig(OUT / 'bound_fields.png', dpi=170); plt.close(fig)

    fig, axes = plt.subplots(1, 2, figsize=(11, 4.5), constrained_layout=True)
    for r, name, color in zip(rs, NAMES, [PURPLE, TEAL]):
        steps = [x['budget'] for x in r['bounds']]
        axes[0].plot(steps, [x['mean_correction'] for x in r['bounds']], 'o-', color=color, label=name)
        axes[1].plot(steps, [100*x['unchanged_fraction_1e6'] for x in r['bounds']], 'o-', color=color, label=name)
    axes[0].set_yscale('log'); axes[0].set_ylabel('Mean nonnegative correction [model value]')
    axes[1].set_ylabel('Interior samples changed by ≤ 1e−6 [%]'); axes[1].set_ylim(0, 100)
    for ax in axes:
        ax.set_xlabel('Per-face propagation budget [sweeps]'); ax.grid(alpha=.2); ax.legend()
    fig.suptitle('Every budget has the theoretical ordering bound; more sweeps retain more cached values\n'
                 'Cold-seeded target-grid propagation; no direct/reference input. This is not a runtime optimization.', fontsize=11)
    fig.savefig(OUT / 'bound_budgets.png', dpi=170); plt.close(fig)

    paths = [OUT / (robot + '_upward_certificate.json') for robot in ROBOTS]
    if not all(p.exists() for p in paths):
        return
    warm = [json.loads(p.read_text()) for p in paths]
    if not all(r['trace'][-1]['certified'] for r in warm):
        return
    fig, axes = plt.subplots(2, 2, figsize=(11, 8), constrained_layout=True)
    for row, (robot, name, r) in enumerate(zip(ROBOTS, NAMES, warm)):
        z = np.load(OUT / (robot + '_upward_certificate.npz'))
        im = axes[row, 0].pcolormesh(z['x'], z['y'], (z['B']-z['U']).T,
                                   shading='nearest', cmap='YlOrBr', vmin=0, vmax=.15)
        axes[row, 0].set_aspect('equal')
        axes[row, 0].set_xlabel("anchor x′ [model units]"); axes[row, 0].set_ylabel("anchor y′ [model units]")
        axes[row, 0].set_title(name + ' | warm projection correction B − U')
        fig.colorbar(im, ax=axes[row, 0], shrink=.8, label='Nonnegative correction [model value]')
        trace = r['trace']; ax = axes[row, 1]
        ax.plot([s['sweeps'] for s in trace], [max(s['positive_residual'], 1e-18) for s in trace], 'o-', color=PURPLE)
        ax.set_yscale('log'); ax.grid(alpha=.2)
        ax.set_xlabel('Full-grid upward sweeps'); ax.set_ylabel('max(F_up(B) − B, 0)')
        ax.set_title(name + ' | certificate check, no reference input')
        ax.text(.05, .35, f"Final: {trace[-1]['sweeps']} sweeps\nPositive residual = exactly 0\nViolating nodes = 0\n"
                f"After joint update: error {r['joint_update']['error']['max_abs']:.3g}", transform=ax.transAxes, fontsize=10)
        ax.text(.03, .04, 'Zero is displayed at 1e−18 only for the log axis', transform=ax.transAxes, fontsize=8)
    fig.suptitle('Warm reference-free bound: actual cached union → upward projection → exact supersolution check\n'
                 'Only the final zero-residual check certifies ordering; intermediate iterates are not certified.', fontsize=11)
    fig.savefig(OUT / 'warm_certificate.png', dpi=170); plt.close(fig)


if __name__ == '__main__':
    main()
