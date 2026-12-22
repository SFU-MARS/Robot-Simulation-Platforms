"""Run paired, frozen scenarios. Example: python -m benchmarks.run --robot burger --limit 1 --out outputs/pilot"""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor, as_completed
from functools import lru_cache
from multiprocessing import get_context
import csv
import json
import os
import platform
from dataclasses import replace
import subprocess
from pathlib import Path
from importlib.metadata import version

import numpy as np
import yaml

from benchmarks.guided import GuidedMPPI
from benchmarks.executed_feedback import Feedback
from benchmarks.paired import compare
from benchmarks.scenarios import ROOT, digest, replication_manifest, validate_set
from experiments.filter_batch import worlds
from nav_core.mapping import OccupancyGrid
from nav_core.nominal import make_nominal
from nav_core.robots import ROBOTS_DIR, load_profile
from nav_core.safety import make_filter, load_v0
from nav_core.sim import run_episode

PRIMARY = [f'M{i}' for i in range(8)]


def common_study(*, feedback='mean'):
    """Fixed paired comparison. Map tolerance scales with the sensor grid."""
    cfg = yaml.safe_load((ROOT/'study.yaml').read_text())
    cfg['safety'].update(short_face_support=True, face_tol_cells=1.5)
    cfg['cbf']['primitive_extension'] = True
    cfg['methods']['M5']['window_extension'] = True
    if feedback not in ('shifted', 'last', 'mean'):
        raise ValueError('unknown common feedback mode')
    if feedback != 'shifted':
        cfg['executed_feedback'] = feedback
    return cfg


def options(cfg, robot, method):
    settings = dict(cfg['methods'][method])
    kind = settings.pop('filter')
    if kind == 'none':
        return kind, {}
    settings.update(cfg['safety'])
    if settings['placement'] != 'inward' or settings['cut']:
        raise ValueError('benchmark v1 requires inward, uncut faces')
    if kind == 'hj_cbf':
        settings.update(cfg['cbf'])
    if settings['corners']:
        settings.update(cfg['repair'], corner_grouping=cfg['robots'][robot]['corner_grouping'])
        # The frozen v1 runs predate active-set ordering. Preserve their historical initialization.
        settings.setdefault('corner_warm', 'value')
    return kind, settings


def conflict_windows(distances, modified, dt, cfg):
    """Overlapping windows, measured against the best distance attained within each window."""
    n = max(1, int(round(cfg['seconds'] / dt)))
    if len(modified) < n:
        return []
    d = np.lib.stride_tricks.sliding_window_view(np.asarray(distances), n + 1)
    m = np.lib.stride_tricks.sliding_window_view(np.asarray(modified), n)
    stuck = d[:, 0] - d.min(axis=1) < cfg['min_progress_m']
    return np.flatnonzero(stuck & (m.mean(axis=1) >= cfg['modified_fraction'])).tolist()


def episode(profile, spec, case, cfg, nominal, method, v0, out, *, feedback=None, observer=None):
    robot = cfg['robots'][profile.name]
    kind, kw = options(cfg, profile.name, method)
    if cfg.get('audit_cbf') and kind == 'hj_cbf':
        kw['monitor'] = True
    gate = make_filter(profile, kind, v0, **kw)
    if (kw.get('corners') and kw.get('corner_mode') == 'delayed'
            and kw.get('corner_queue', 'fifo') == 'fifo'):
        gate.repair_trace = []
    args = dict(cfg['mppi'], seed=case['mppi_seed'], margin=robot['mppi_margin']) if nominal in ('mppi', 'local_mppi') else {}
    planner = make_nominal(profile, nominal, **args)
    if observer is not None:
        observer.attach(gate)
    if 'executed_feedback' in cfg:
        if feedback is not None or nominal != 'mppi' or kind != 'hj_cbf':
            raise ValueError('common feedback requires a single MPPI/HJ-CBF feedback policy')
        feedback = Feedback(cfg['executed_feedback'])
    safety = gate
    guided = cfg.get('guidance')
    if guided is not None:
        if nominal != 'mppi' or kind != 'hj_cbf':
            raise ValueError('Option C requires MPPI and hj_cbf')
        planner = GuidedMPPI(planner, gate, **guided)
        safety = planner.filter
    world = spec['w']
    grid = None if spec['grid'] is None else OccupancyGrid(*spec['grid'], profile.map.resolution)
    goal = np.array(case['goal'])
    log = []
    scale = profile.model.u_high
    prev = {}
    audit = None
    if cfg.get('audit_cbf') and kind == 'hj_cbf':
        from benchmarks.cbf_audit import CBFAudit
        audit = CBFAudit()

    last_scene = None

    def record(t, x, u, us, mapping, planning, filtering):
        nonlocal last_scene
        delta = np.linalg.norm((us - u) / scale, axis=1)
        stats = {k: getattr(gate, k, 0) for k in ('infeasible','corner_seconds','corner_stale','corner_solves')}
        changes = {k: stats[k] - prev.get(k, 0) for k in stats}
        prev.update(stats)
        if getattr(gate, 'risk', None) is not None:
            changes['risk'] = gate.risk
            changes['guard_active'] = gate.guard_active
            changes['stale_here'] = gate.corner_stale_here
            changes['queue_choices'] = getattr(gate, 'queue_choices', 0)
            changes['queue_changes'] = getattr(gate, 'queue_changes', 0)
        if getattr(gate, 'window_entry', False):
            changes['entry_events'] = gate.entry_events
        if observer is not None:
            changes.update(observer.record(gate, x, t, grid))
        if cfg.get('geometry_audit'):
            # Compare map revisions at the same state. Outside the timed control path.
            changes['geometry'] = gate.geometry_audit(x, last_scene)
            last_scene = gate.model
        if audit is not None:
            changes['cbf'] = audit.record(gate, x, u, changes['infeasible'])
        if guided is not None:
            changes.update(hj_cost_s=planner.hj_cost_s, scene_s=planner.scene_s)
        log.append(dict(t=t, state=x.tolist(), nominal=u.tolist(), commands=us.tolist(),
                        modified=bool(delta.max() > 1e-9), deviation=float(delta.mean()),
                        goal_m=float(np.linalg.norm(x[:2]-goal)), mapping_s=mapping,
                        planning_s=planning, filter_s=filtering, total_s=mapping+planning+filtering,
                        **changes))

    ep = run_episode(profile, world, case['start'], goal, planner, safety=safety, grid=grid,
                     goal_radius=robot['goal_radius'], seed=case['lidar_seed'], noise_std=cfg['noise_std'],
                     t_max=cfg['t_max'], on_decision=record,
                     on_applied=None if feedback is None else lambda u, us: feedback(planner, u, us))
    distances = [r['goal_m'] for r in log] + [float(np.linalg.norm(ep.traj[-1, :2]-goal))]
    modified = [r['modified'] for r in log]
    flags = conflict_windows(distances, modified, profile.ctrl_dt, cfg['conflict'])
    times = np.array([r['total_s'] for r in log])
    count = len(log)
    infeasible = getattr(gate, 'infeasible', None)
    n_sub = count * gate.n_sub if kind == 'hj_cbf' else 0
    path = float(np.linalg.norm(np.diff(ep.traj[:, :2], axis=0), axis=1).sum())
    name = f"{case['id']}_{method}"
    trace = dict(decisions=log, flagged_window_indices=flags, trajectory=ep.traj.tolist())
    if 'executed_feedback' in cfg:
        trace['feedback_count'] = feedback.count
    if getattr(gate, 'repair_trace', None) is not None:
        trace['repairs'] = gate.repair_trace
    (out / f'{name}.json').write_text(json.dumps(trace, allow_nan=False))
    return dict(id=case['id'], world=case['world'], method=method, nominal=nominal, status=ep.status,
                error=ep.error, time_s=ep.t, path_m=path, steps=count,
                min_clearance_m=float(world.distance(ep.traj[:, :2]).min()-profile.footprint_radius),
                modified_periods=sum(modified), interventions=getattr(gate, 'interventions', 0),
                backup_rejections=getattr(gate, 'backup_interventions', gate.interventions if kind=='backup' else None),
                cbf_infeasible=infeasible, cbf_substeps=n_sub if kind=='hj_cbf' else None,
                cbf_infeasible_rate=infeasible/n_sub if n_sub else None,
                mean_control_deviation=float(np.mean([r['deviation'] for r in log])) if count else None,
                conflict_review=bool(flags and ep.status=='timeout'),
                corner_solves=getattr(gate,'corner_solves',0), corner_stale=getattr(gate,'corner_stale',0),
                corner_prioritized=getattr(gate,'corner_prioritized',0),
                corner_point_updates=getattr(gate,'corner_point_updates',0),
                corner_unconverged=getattr(gate,'corner_unconverged',0),
                corner_s=getattr(gate,'corner_seconds',0), model_delay_s=getattr(gate,'corner_delay_seconds',0),
                decision_p95_ms=float(np.percentile(times,95)*1000) if count else None,
                deadline_misses=int((times > profile.ctrl_dt).sum()))


def write_rows(path, rows):
    tmp = path.with_suffix('.tmp')
    with tmp.open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    tmp.replace(path)


def summarize(rows, methods):
    summary = []
    for name in methods:
        subset = [r for r in rows if r['method']==name]
        counts = Counter(r['status'] for r in subset)
        denom = sum(r['cbf_substeps'] or 0 for r in subset)
        summary.append(dict(method=name, episodes=len(subset),
                            **{s: counts[s] for s in ('reached','collision','timeout','init_failed','filter_error','unsupported')},
                            min_clearance_m=min(r['min_clearance_m'] for r in subset),
                            conflict_review=sum(r['conflict_review'] for r in subset),
                            cbf_infeasible_rate=sum(r['cbf_infeasible'] or 0 for r in subset)/denom if denom else None))
    return summary


def git(*args):
    return subprocess.check_output(['git', *args], cwd=ROBOTS_DIR.parent, text=True).strip()


@lru_cache(maxsize=1)
def worker_inputs(robot, sensor_range):
    # Each spawned process loads its own read-only V0 once. Planners, filters,
    # maps and random generators are constructed afresh inside each episode.
    p = load_profile(robot).require_ready()
    p = replace(p, sensor=replace(p.sensor, range=sensor_range))
    return p, worlds(p), load_v0(ROBOTS_DIR.parent / p.base_value)


def run_one(robot, sensor_range, case, cfg, nominal, method, out):
    profile, ws, v0 = worker_inputs(robot, sensor_range)
    return episode(profile, ws[case['world']], case, cfg, nominal, method, v0, out)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--robot', required=True, choices=['burger','qbot','qbot_forward'])
    ap.add_argument('--split', choices=['dev','test'], default='dev')
    ap.add_argument('--nominal', choices=['mppi','pursuit'], default='mppi')
    ap.add_argument('--methods', nargs='+', default=PRIMARY)
    ap.add_argument('--guard-on-warning', action='store_true', help='dev-only strict CBF margin ablation')
    ap.add_argument('--relax-rate', action='store_true', help='dev-only CBF rate relaxation with successor floor')
    ap.add_argument('--window-policy', choices=('entry', 'extension'),
                    help='experimental M5 spatial boundary treatment, logged in resolved_config.yaml')
    ap.add_argument('--audit-cbf', action='store_true', help='dev-only CBF event and dense-search diagnostics')
    ap.add_argument('--geometry-audit', action='store_true', help='log fixed-state map and window changes on dev')
    ap.add_argument('--noise-std', type=float, help='dev-only range noise standard deviation in metres')
    ap.add_argument('--short-face-support', action='store_true', help='short chord refit on dev or paired QBot fit study')
    ap.add_argument('--face-tol-cells', type=float, help='dev-only obstacle fit tolerance in grid cells')
    ap.add_argument('--qbot-fit-study', action='store_true',
                    help='paired QBot test with one-cell fit, or original tolerance with --short-face-support')
    ap.add_argument('--corner-queue', choices=['fifo', 'priority', 'deadline'],
                    help='development-only repair scheduler comparison')
    ap.add_argument('--corner-warm', choices=['active_set', 'cold', 'value'],
                    help='development repair initialization override (frozen v1 uses value)')
    ap.add_argument('--option-c', action='store_true', help='reproduce the archived soft-cost experiment (dev only)')
    ap.add_argument('--common-study', action='store_true',
                    help='both robots: support, two spatial extensions and matched feedback on M4/M5')
    ap.add_argument('--common-feedback', choices=('shifted', 'last', 'mean'),
                    help='MPPI warm start for --common-study (default: mean)')
    ap.add_argument('--replication', action='store_true', help='use the separate seed-43 test set')
    ap.add_argument('--dev-manifest', type=Path, help='alternate validated dev start/goal pairs')
    ap.add_argument('--config', type=Path, default=ROOT/'v1.yaml')
    ap.add_argument('--indices', nargs='+', type=int, help='explicit zero-based development case indices')
    ap.add_argument('--limit', type=int, help='number of dev cases')
    ap.add_argument('--offset', type=int, default=0, help='zero-based first dev case')
    ap.add_argument('--workers', type=int, default=1, help='independent simulation processes')
    ap.add_argument('--out', type=Path, required=True)
    args = ap.parse_args()
    if args.workers < 1:
        ap.error('workers must be positive')
    if args.offset < 0 or (args.offset and args.split != 'dev'):
        ap.error('offset is only for dev cases')
    if args.limit is not None and (args.split!='dev' or args.limit<1):
        ap.error('limit is for positive dev subsets only')
    if len(set(args.methods)) != len(args.methods):
        ap.error('duplicate method')
    profile = load_profile(args.robot).require_ready()
    cfg = yaml.safe_load(args.config.read_text())
    if args.robot == 'qbot_forward' and not (
            args.replication and args.nominal == 'mppi' and
            cfg == yaml.safe_load((ROOT/'study.yaml').read_text()) and
            (args.common_study or args.methods == ['M0'])):
        ap.error('qbot_forward requires study.yaml --replication with M0 or --common-study M4 M5')
    if args.qbot_fit_study:
        if (args.robot != 'qbot' or args.split != 'test' or args.nominal != 'mppi'
                or set(args.methods) != {'M4', 'M5'} or args.face_tol_cells is not None
                or args.window_policy or cfg != yaml.safe_load((ROOT/'study.yaml').read_text())):
            ap.error('QBot fit study requires study.yaml, qbot test, MPPI and both M4 M5 without other overrides')
        if not args.short_face_support:
            cfg['safety']['face_tol_cells'] = 1.
    if args.window_policy:
        if 'M5' not in args.methods or args.relax_rate or args.guard_on_warning or args.option_c:
            ap.error('window policy requires M5 without other CBF or planning ablations')
        cfg['methods']['M5']['window_' + args.window_policy] = True
    if args.geometry_audit:
        cfg['geometry_audit'] = True
    if cfg.get('geometry_audit') and (args.split != 'dev' or not set(args.methods) <= {'M4', 'M5'}
                                      or not cfg['cbf'].get('monitor')):
        ap.error('geometry audit requires monitored dev M4/M5')
    if args.noise_std is not None:
        if args.split != 'dev' or not np.isfinite(args.noise_std) or args.noise_std < 0:
            ap.error('noise override requires dev and a finite nonnegative value')
        cfg['noise_std'] = args.noise_std
    if args.short_face_support:
        cfg['safety']['short_face_support'] = True
    if cfg['safety'].get('short_face_support') and ((args.split != 'dev' and not args.qbot_fit_study)
                                                   or cfg['safety']['primitives'] != 'faces'):
        ap.error('short-face support requires faces and dev or the paired QBot fit study')
    if args.face_tol_cells is not None:
        cfg['safety']['face_tol_cells'] = args.face_tol_cells
    tol = cfg['safety'].get('face_tol_cells')
    if tol is not None and ((args.split != 'dev' and not args.qbot_fit_study) or cfg['safety']['primitives'] != 'faces'
                            or not np.isfinite(tol) or tol <= 0):
        ap.error('face tolerance requires dev, faces and a finite positive value')
    if args.guard_on_warning:
        if args.relax_rate or args.option_c:
            ap.error('isolate warning intervention from rate relaxation and guided planning')
        cfg['cbf']['guard_on_warning'] = True
    if args.audit_cbf or args.relax_rate or args.guard_on_warning:
        if args.split != 'dev' or not set(args.methods) <= {'M4', 'M5'}:
            ap.error('CBF diagnostics and rate relaxation require dev M4/M5')
        cfg['audit_cbf'] = True
        if args.relax_rate:
            cfg['cbf']['relax_rate'] = True
    if args.corner_queue:
        if args.split != 'dev' or not any(cfg['methods'][m].get('corners') for m in args.methods):
            ap.error('--corner-queue requires dev and repair')
        cfg['repair']['corner_queue'] = args.corner_queue
    if args.corner_warm:
        if args.split != 'dev' or not any(cfg['methods'][m].get('corners') for m in args.methods):
            ap.error('--corner-warm requires dev and at least one repair method')
        cfg['repair']['corner_warm'] = args.corner_warm
    if 'guidance' in cfg:
        ap.error('use --option-c with the unchanged baseline config')
    if args.option_c:
        if args.split != 'dev' or args.nominal != 'mppi' or not set(args.methods) <= {'M4', 'M5'}:
            ap.error('--option-c requires dev MPPI with --methods M4 and/or M5')
        cfg['guidance'] = yaml.safe_load((ROOT/'option_c.yaml').read_text())
    if 'executed_feedback' in cfg:
        ap.error('use --common-study for the paired feedback protocol')
    if args.common_feedback and not args.common_study:
        ap.error('--common-feedback requires --common-study')
    if args.common_study:
        # Allow independent forward batches so M4 can run while M5 sizing is audited.
        matched = set(args.methods) == {'M4', 'M5'}
        if args.robot == 'qbot_forward':
            matched = bool(args.methods) and set(args.methods) <= {'M4', 'M5'}
        if (args.nominal != 'mppi' or not matched or args.qbot_fit_study
                or cfg != yaml.safe_load((ROOT/'study.yaml').read_text())):
            ap.error('--common-study requires study.yaml, MPPI and M4/M5 (both unless qbot_forward)')
        cfg = common_study(feedback=args.common_feedback or 'mean')
    if args.dev_manifest and args.split != 'dev':
        ap.error('alternate manifests are restricted to dev')
    manifest = args.dev_manifest or ROOT/'scenarios'/f'{args.robot}_{args.split}.json'
    if args.replication:
        if args.split != 'test' or cfg['seed'] != 42:
            ap.error('--replication requires test and the original seed-42 protocol')
        manifest, cfg = replication_manifest(args.robot, args.split, cfg)
    data = json.loads(manifest.read_text())
    validate_set(data, profile, cfg, args.split)
    sensor_range = cfg['robots'][args.robot].get('sensing_range', profile.sensor.range)
    if not np.isfinite(sensor_range) or sensor_range <= profile.sensor.range_min:
        ap.error('invalid sensing range')
    profile = replace(profile, sensor=replace(profile.sensor, range=sensor_range))
    selected = data['cases'][args.offset:][:args.limit]
    if args.indices is not None:
        if args.split != 'dev' or args.limit is not None or args.offset or len(set(args.indices)) != len(args.indices):
            ap.error('use distinct --indices on dev without --offset or --limit')
        if min(args.indices) < 0 or max(args.indices) >= len(data['cases']):
            ap.error('invalid dev index')
        selected = [data['cases'][i] for i in args.indices]
    if not selected:
        ap.error('no cases selected')
    resolved = {m: options(cfg, args.robot, m) for m in args.methods}
    asset = ROBOTS_DIR.parent/profile.base_value
    if args.workers == 1:
        v0 = load_v0(asset)
        ws = worlds(profile)
    elif any(kw.get('corners') and kw.get('corner_mode') != 'sync'
             and kw.get('corner_delay') != 'model' for _, kw in resolved.values()):
        ap.error('parallel repair runs need synchronous or modeled window availability')
    out = args.out
    out.mkdir(parents=True, exist_ok=False)
    (out/'trajectories').mkdir()
    (out/'profile.yaml').write_bytes((ROBOTS_DIR/f'{args.robot}.yaml').read_bytes())
    resolved_cfg = dict(cfg, selected=resolved, nominal=args.nominal, robot=args.robot,
                        split=args.split, effective_sensing_range=sensor_range)
    (out/'resolved_config.yaml').write_text(yaml.safe_dump(resolved_cfg))
    (out/'scenarios.json').write_text(json.dumps(dict(data, cases=selected), indent=2))
    meta = dict(commit=git('rev-parse','HEAD'), fast_brt=git('-C','fast-brt','rev-parse','HEAD'),
                dirty=git('status','--porcelain'), python=platform.python_version(), platform=platform.platform(),
                cpu=platform.processor(), machine=platform.machine(),
                threads={k: os.environ.get(k) for k in ['NUMBA_NUM_THREADS', 'OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS']},
                versions={p:version(p) for p in ['numpy','scipy','contourpy','pyyaml']},
                v0_sha256=digest(asset), config_sha256=digest(args.config), manifest_sha256=digest(manifest),
                source_sha256={str(p.relative_to(ROOT.parent)):digest(p) for folder in
                               [ROOT, ROOT.parent/'nav_core', ROOT.parent/'experiments'] for p in folder.rglob('*.py')})
    meta['workers'] = args.workers
    meta['repair_source_sha256'] = {str(p.relative_to(ROBOTS_DIR.parent)):digest(p)
        for p in (ROBOTS_DIR.parent/'fast-brt'/'fast_brt').rglob('*.py')}
    if args.option_c:
        meta['guidance_sha256'] = digest(ROOT/'option_c.yaml')
    (out/'metadata.json').write_text(json.dumps(meta,indent=2))
    jobs = [(case, m) for case in selected for m in args.methods]
    completed = {}

    def record(i, result):
        completed[i] = result
        print(result['id'], result['method'], result['status'], round(result['time_s'], 2),
              result['cbf_infeasible'], flush=True)
        write_rows(out/'episodes.csv', [completed[k] for k in sorted(completed)])

    if args.workers == 1:
        for i, (case, m) in enumerate(jobs):
            record(i, episode(profile, ws[case['world']], case, cfg, args.nominal, m, v0, out/'trajectories'))
    else:
        with ProcessPoolExecutor(args.workers, mp_context=get_context('spawn')) as pool:
            tasks = {pool.submit(run_one, args.robot, sensor_range, case, cfg, args.nominal, m,
                                 out/'trajectories'): i for i, (case, m) in enumerate(jobs)}
            for task in as_completed(tasks):
                record(tasks[task], task.result())
    rows = [completed[i] for i in range(len(jobs))]
    write_rows(out/'summary.csv', summarize(rows, args.methods))
    paired = list(compare(rows))
    if paired:
        write_rows(out/'paired.csv', paired)


if __name__ == '__main__':
    main()
