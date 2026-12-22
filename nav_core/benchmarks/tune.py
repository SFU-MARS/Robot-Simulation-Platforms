"""Run the development-only, paired parameter screen using the normal benchmark runner."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
import csv
from pathlib import Path
import subprocess
import sys

import yaml

from benchmarks.run import write_rows
from benchmarks.scenarios import ROOT

SCREEN = [20, 10, 0, 21, 11, 1]


def variants(base, robot, stage):
    yield 'base', deepcopy(base)
    qbot = robot == 'qbot'
    if stage == 'planner':
        changes = [('sensing_range', 3.5 if qbot else 1.2), ('horizon', 20), ('horizon', 45),
                   ('mppi_margin', 0.04 if qbot else 0.02), ('mppi_margin', 0.02 if qbot else 0.05)]
    elif stage == 'range':
        changes = [('sensing_range', 3.5 if qbot else 1.2)]
    elif stage == 'filter':
        changes = [('gamma', 0.1), ('gamma', 0.4), ('margin', 0.01), ('margin', 0.02)]
    else:
        raise ValueError(stage)
    for key, value in changes:
        cfg = deepcopy(base)
        if key in ('sensing_range', 'mppi_margin'):
            cfg['robots'][robot][key] = value
        elif stage == 'planner':
            cfg['mppi'][key] = value
        else:
            cfg['cbf'][key] = value
        yield f'{key}_{value}', cfg


def launch(job):
    robot, path, methods, indices = job
    subprocess.run([sys.executable, '-m', 'benchmarks.run', '--robot', robot, '--config', str(path),
                    '--out', str(path.with_suffix('')), '--methods', *methods,
                    '--indices', *map(str, indices)], check=True)


def report(directory):
    """Account for every screened case and retain the paired changes relative to base."""
    results = []
    for config in sorted(directory.glob('*.yaml')):
        robot, label = config.stem.split('_', 1)
        run = config.with_suffix('')
        with (run/'summary.csv').open() as f:
            summaries = list(csv.DictReader(f))
        for summary in summaries:
            def statuses(path):
                with (path/'episodes.csv').open() as f:
                    rows = [r for r in csv.DictReader(f) if r['method'] == summary['method']]
                if [r['id'] for r in rows] != [f'{robot}_dev_{i:03}' for i in SCREEN]:
                    raise ValueError(f'incomplete screen in {path}')
                return [r['status'] for r in rows]

            before = statuses(directory/f'{robot}_base')
            after = statuses(run)
            changes = [f'{i:03} {a} -> {b}' for i, a, b in zip(SCREEN, before, after) if a != b]
            results.append(dict(robot=robot, variant=label, **summary, changes=' | '.join(changes)))
    write_rows(directory/'screen.csv', results)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage', choices=['planner', 'range', 'filter'])
    parser.add_argument('--robots', nargs='+', choices=['burger','qbot'], default=['burger','qbot'])
    parser.add_argument('--config', type=Path, default=ROOT/'v1.yaml')
    parser.add_argument('--workers', type=int, default=2)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    if args.workers < 1 or len(set(args.robots)) != len(args.robots):
        parser.error('use positive workers and distinct robot names')
    base = yaml.safe_load(args.config.read_text())
    args.out.mkdir(parents=True, exist_ok=False)
    jobs = []
    for robot in args.robots:
        for label, cfg in variants(base, robot, args.stage):
            path = args.out / f'{robot}_{label}.yaml'
            path.write_text(yaml.safe_dump(cfg))
            methods = {'planner': ['M0'], 'range': ['M0', 'M4'], 'filter': ['M4']}[args.stage]
            jobs.append((robot, path, methods, SCREEN))
    with ThreadPoolExecutor(args.workers) as pool:
        list(pool.map(launch, jobs))
    report(args.out)


if __name__ == '__main__':
    main()
