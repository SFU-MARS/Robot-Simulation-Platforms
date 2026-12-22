"""Summarize matched QBot M5 runs with --geometry-audit at zero and 1 cm noise."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path

import numpy as np
import yaml

from benchmarks.filter_report import window_rows
from benchmarks.fit_probe import FITS
from benchmarks.study_report import check_trace
from experiments.filter_batch import worlds
from benchmarks.run import write_rows
from benchmarks.scenarios import ROOT, generate, validate_set
from nav_core.robots import load_profile


def changes(ds):
    """Current-state sign loss and drop, independent of movement between decisions."""
    events = []
    for d in ds[1:]:
        g = d['geometry']
        raw, prev = g['raw_mm'], g['prior_raw_mm']
        h, prior = d['risk']['h_mm'], g['prior_full_mm']
        if prior > prev + 1e-6 or h > raw + 1e-6:
            raise ValueError('repair increased h')
        events.append(dict(raw_drop=prev - raw, full_drop=prior - h,
                           raw_loss=prev >= 0 > raw, full_loss=prior >= 0 > h,
                           window_loss=prior >= 0 > h and raw >= 0,
                           near=0 <= prev <= 50))
    return events


def group(folder, name, noise, reference, settings):
    cfg = yaml.safe_load((folder/'resolved_config.yaml').read_text())
    fit = {k: cfg['safety'][k] for k in ('face_tol_cells', 'short_face_support') if k in cfg['safety']}
    if (cfg['robot'], cfg['split'], cfg['nominal'], cfg['noise_std'], fit, cfg['geometry_audit']) != (
            'qbot', 'dev', 'mppi', noise, FITS[name], True):
        raise ValueError(f'unexpected settings in {folder}')
    for key in ('t_max', 'mppi', 'cbf', 'repair', 'robots', 'methods', 'seed'):
        if cfg[key] != settings[key]:
            raise ValueError(f'changed {key} in {folder}')
    if cfg['safety'] != dict(settings['safety'], **FITS[name]):
        raise ValueError(f'changed safety options in {folder}')
    profile = load_profile('qbot')
    ws = worlds(profile)
    data = json.loads((folder/'scenarios.json').read_text())
    if data != reference:
        raise ValueError('mismatched scenarios or seeds')
    with (folder/'episodes.csv').open() as f:
        rows = list(csv.DictReader(f))
    if [(r['id'], r['method']) for r in rows] != [(c['id'], 'M5') for c in data['cases']]:
        raise ValueError(f'incomplete {folder}')
    steps, events, episodes, solves = [], [], [], []
    for r, case in zip(rows, reference["cases"]):
        trace = json.loads((folder/'trajectories'/f"{r['id']}_M5.json").read_text())
        check_trace(r, case, trace, profile, ws[case['world']]['w'], cfg)
        window_rows(r, trace, profile)
        ds = trace['decisions']
        diff = changes(ds)
        if len(ds) != int(r['steps']) or len(trace['repairs']) != int(r['corner_solves']):
            raise ValueError('incomplete trace')
        steps.extend(ds)
        events.extend(diff)
        solves.extend(trace['repairs'])
        episodes.append(dict(fit=name, noise_m=noise, id=r['id'], world=r['world'], status=r['status'],
                             min_mm=float(r['min_clearance_m']) * 1000, steps=len(ds),
                             failures=int(r['cbf_infeasible']), solves=int(r['corner_solves']),
                             points=int(r['corner_point_updates']),
                             **{k: sum(d[k] for d in diff) for k in ('raw_loss', 'full_loss', 'window_loss')}))
    near = [e for e in events if e['near']]
    outcomes = Counter(r['status'] for r in rows)
    if set(outcomes) - {'reached', 'collision', 'timeout'}:
        raise ValueError(outcomes)
    sums = {key: sum(e[key] for e in episodes)
            for key in ('steps', 'solves', 'points', 'failures', 'raw_loss', 'full_loss', 'window_loss')}
    if sums['points'] != sum(s['point_updates'] for s in solves):
        raise ValueError('point update mismatch')
    stats = dict(fit=name, noise_m=noise, reached=outcomes['reached'], collision=outcomes['collision'],
                 timeout=outcomes['timeout'], min_mm=min(r['min_mm'] for r in episodes), **sums,
                 near_steps=len(near), near_drop10=sum(d['raw_drop'] >= 10 for d in near),
                 total_changes=len(events), mean_faces=np.mean([d['geometry']['faces'] for d in steps]),
                 points_per_tick=sums['points'] / len(steps),
                 service_s=sum(j['ready_s'] - j['begin_s'] for j in solves),
                 service_p50=np.median([j['ready_s'] - j['begin_s'] for j in solves]),
                 latency_p95=np.percentile([j['ready_s'] - j['submit_s'] for j in solves], 95),
                 unconverged=sum(not j['converged'] for j in solves))
    return stats, episodes


def fresh(root):
    """Separate exploratory split. Preserve the original dev and test manifests."""
    cfg = yaml.safe_load((ROOT/'study.yaml').read_text())
    cfg['seed'] = 314159
    cfg['per_family']['dev'] = 4
    cfg['noise_std'] = .01
    p = load_profile('qbot')
    data = generate(p, cfg, 'dev')
    validate_set(data, p, cfg, 'dev')
    root.mkdir(parents=True, exist_ok=False)
    (root/'study.yaml').write_text(yaml.safe_dump(cfg))
    (root/'qbot_dev.json').write_text(json.dumps(data, indent=2))


def plot(stats, path):
    """Use exposure-normalized costs alongside paired counts."""
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt
    from matplotlib.lines import Line2D

    ink, teal, rust = '#17344C', '#00786F', '#B24C25'
    labels = ['6 cm', '4 cm', '6 cm + support']
    fig, axs = plt.subplots(2, 2, figsize=(10, 5.8))
    fig.subplots_adjust(left=.16, right=.945, top=.81, bottom=.14, wspace=.58, hspace=.6)
    fig.text(.036, .923, 'normal-QBot   /   M5 on 30 paired development cases', weight='bold', color=ink, fontsize=15)
    metrics = [
        ('A   Goals reached', lambda r: r['reached'], 30, '.0f'),
        ('B   Strict failures per 1,000 substeps', lambda r: 500 * r['failures'] / r['steps'], None, '.2f'),
        ('C   Raw sign losses per 1,000 revisions',
         lambda r: 1000 * r['raw_loss'] / r['total_changes'], None, '.2f'),
        ('D   PDE updates per tick (millions)', lambda r: r['points_per_tick'] / 1e6, None, '.2f')]
    for ax, (label, value, xmax, fmt) in zip(axs.flat, metrics):
        ax.set_title(label, fontsize=11, color=ink, weight='bold', loc='left', pad=9)
        ax.set_yticks([2, 1, 0], labels)
        limit = xmax or max(value(r) for r in stats)
        for idx, name in enumerate(FITS):
            pair = [r for r in stats if r['fit'] == name]
            for row, shift, color in zip(pair, [.14, -.14], [teal, rust]):
                v = value(row)
                y = 2 - idx + shift
                ax.plot([0, v], [y, y], lw=2, color=color, alpha=.45)
                ax.plot(v, y, 'o', color=color, ms=6, clip_on=False)
                ax.text(v + .036 * limit, y, format(v, fmt), color=color, va='center', fontsize=9)
        ax.set(xlim=(0, limit * 1.22), ylim=(-.42, 2.42))
        ax.spines[:].set_visible(False)
        if xmax:
            ax.set_xticks([0, 5, 10, 15, 20, 25, 30])
        ax.tick_params(length=0, labelsize=9, colors=ink)
        ax.grid(axis='x', lw=.55, color='#dce4e9')
        ax.set_axisbelow(True)
    fig.legend([Line2D([], [], marker='o', ls='none', color=c) for c in (teal, rust)],
               ['Clean', '1 cm noise'], frameon=False, ncol=2, loc='upper right', bbox_to_anchor=(.98, .975))
    fig.text(.037, .035, 'Raw sign loss: h goes from nonnegative to negative at the same state after a map update, before local update.',
             color=ink, fontsize=9)
    fig.savefig(path, dpi=180)
    plt.close(fig)


def main(root, validation=False, figure=None):
    stats, cases = [], []
    cfg = yaml.safe_load(((root if validation else ROOT)/'study.yaml').read_text())
    reference = json.loads(((root if validation else ROOT/'scenarios')/'qbot_dev.json').read_text())
    validate_set(reference, load_profile('qbot'), cfg, 'dev')
    for i in ((1,) if validation else (0, 1)):
        for name in FITS:
            summary, episodes = group(root/f'{name}{i}', name, i * .01, reference, cfg)
            stats.append(summary)
            cases.extend(episodes)
            print(name, i, summary)
    write_rows(root/'fit_summary.csv', stats)
    write_rows(root/'fit_cases.csv', cases)
    if figure is not None:
        plot(stats, figure)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--plot', type=Path, help='also draw the two-noise development comparison')
    mode.add_argument('--validation', action='store_true', help='summarize the three fresh validation runs')
    mode.add_argument('--fresh', action='store_true', help='generate a separate 12-case validation set')
    args = parser.parse_args()
    if args.fresh:
        fresh(args.root)
    else:
        main(args.root, args.validation, args.plot)
