"""Summarize completed T1/T2 checkpoints without changing acceptance metrics."""
import argparse
import json
from pathlib import Path

import numpy as np

from benchmarks.a_scenarios import load
from benchmarks.a_theory_validation import write_json


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, default=Path('benchmarks/results/experiment_a/theory_validation'))
    args = ap.parse_args()
    expected = [c['id'] for c in load()['cases']]
    cases = [json.loads((args.out / (name + '.json')).read_text()) for name in expected]
    settings, provenance = cases[0]['settings'], cases[0]['provenance']
    if any(c['settings'] != settings or c['provenance'] != provenance for c in cases):
        raise ValueError('mixed settings or sources')
    groups = {}
    for robot in ('burger', 'qbot_forward'):
        group = [c for c in cases if c['robot'] == robot]
        rows = []
        for k, tol in enumerate(settings['tolerances']):
            levels = [c['levels'][k] for c in group]
            row = dict(tolerance=tol)
            for name in ('union_vs_joint', 'active_vs_full', 'active_vs_joint'):
                row[name] = dict(max_abs=max(r[name]['max_abs'] for r in levels),
                                 miss=sum(r[name]['miss'] for r in levels),
                                 extra=sum(r[name]['extra'] for r in levels),
                                 sign_disagreement_reference_abs_max=max(r[name]['sign_disagreement_reference_abs_max'] for r in levels))
            row['residual_F_max'] = max(r[key]['residual_F'] for r in levels for key in ('joint', 'union_full', 'union_active'))
            row['all_converged'] = all(r[key]['converged'] for r in levels for key in ('joint', 'union_full', 'union_active'))
            rows.append(row)
        groups[robot] = dict(cases=len(group), samples=sum(int(np.prod(c['grid']['shape'])) for c in group), levels=rows,
                            grid_shapes=sorted({tuple(c['grid']['shape']) for c in group}),
                            max_U_minus_ell=max(c['initializer']['max_U_minus_ell'] for c in group),
                            min_U_minus_reference=min(c['levels'][-1]['U_minus_reference_min'] for c in group),
                            longer_joint_max_change=max(c['longer_joint']['difference']['max_abs'] for c in group),
                            max_proposed_increase=max(r[key]['max_proposed_increase'] for c in group
                                                      for r in c['levels'] for key in ('joint', 'union_full')))
    summary = dict(settings=settings, provenance=provenance, completed=len(cases), expected_cases=expected, groups=groups,
                   cases=[dict(id=c['id'], levels=c['levels'], seconds=c['seconds'], grid=c['grid'],
                               initializer=c['initializer'], longer_joint=c['longer_joint']) for c in cases])
    write_json(args.out / 'summary.json', summary)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, 2, figsize=(10, 3.6), constrained_layout=True)
    for ax, name, title in zip(axes, ('union_vs_joint', 'active_vs_full'),
                               ('T1: full U-start vs joint-terminal', 'T2: active vs full U-start')):
        for robot, label, color in [('burger', 'Burger (16 cases)', '#239b92'),
                                     ('qbot_forward', 'Forward-only QBot (16 cases)', '#d97925')]:
            rows = groups[robot]['levels']
            ax.loglog([r['tolerance'] for r in rows], [r[name]['max_abs'] for r in rows],
                      'o-', color=color, label=label)
        ax.set_title(title, fontsize=10)
        ax.set_xlabel('Stopping / activation tolerance')
        ax.set_ylabel('Max. absolute value difference')
        ax.grid(True, which='both', alpha=.2)
        ax.invert_xaxis()
        ax.legend(fontsize=8)
    fig.savefig(args.out / 'tolerance_refinement.png', dpi=180)
    plt.close(fig)
    print(json.dumps(groups, indent=2))
    if not all(r['all_converged'] for g in groups.values() for r in g['levels']):
        raise SystemExit('At least one residual convergence check failed; inspect checkpoints.')


if __name__ == '__main__':
    main()
