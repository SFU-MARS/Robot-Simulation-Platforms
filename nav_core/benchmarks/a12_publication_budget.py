"""Retrospective publication budgets for the fixed-clock P5 trials, in ms."""
from argparse import ArgumentParser
from pathlib import Path

from benchmarks.a_theory_validation import sha, write_json
from benchmarks.a12_native import read


def collect(root):
    rows = []
    for path, digest in sorted(read(root/'feedback.json')['logs'].items()):
        trial = root/path
        if sha(trial) != digest:
            raise ValueError(path)
        data = read(trial)
        if not data['summary']['live']:
            continue
        for job in data['jobs']:
            if job['status'] != 'published' or job['stats']['action'] != 'previous':
                continue
            rows.append(dict(trial=trial.stem, tag=job['tag'], phase=data['summary']['phase'],
                             frontend=1000*(job['submitted']-job['observed']),
                             solve=job['stats']['solve_ms'], sweeps=job['stats']['sweeps'],
                             latency=1000*job['latency_s']))
    return rows


if __name__ == '__main__':
    ap = ArgumentParser()
    ap.add_argument('--p5', required=True, type=Path)
    ap.add_argument('--out', required=True, type=Path)
    args = ap.parse_args()
    if args.out.exists():
        raise FileExistsError(args.out)
    results = collect(args.p5)
    for case in sorted(set(r['trial'].rsplit('_', 1)[0] for r in results)):
        times = [r['latency'] for r in results if r['trial'].startswith(case+'_')]
        print(case, len(times), {ms: sum(t <= ms for t in times) for ms in (40, 100)})
    write_json(args.out, results)
