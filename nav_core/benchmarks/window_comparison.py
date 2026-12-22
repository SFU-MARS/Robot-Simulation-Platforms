"""Validate and compare the original M5 runs and both spatial boundary policies."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path

import numpy as np
import yaml

from benchmarks.run import options
from benchmarks.scenarios import ROOT, digest
from benchmarks.study_report import check_pairs, check_trace
from experiments.filter_batch import worlds
from nav_core.robots import ROBOTS_DIR, load_profile


def compare(baseline, entry, extension):
    """Use the stored full trajectories. Reject different seeds, settings or assets."""
    variants = [('original', baseline, {}, {}),
                ('entry', entry, {'window_entry': True}, {}),
                ('extension', extension, {'window_extension': True}, {})]
    return compare_variants(variants)


def compare_variants(variants):
    """Compare complete Burger M5 runs to the first one, allowing only the listed overrides."""
    profile = load_profile('burger')
    maps = worlds(profile)
    baseline = variants[0][1]
    split = yaml.safe_load((baseline/'resolved_config.yaml').read_text())['split']
    manifest = ROOT/'scenarios'/f'burger_{split}.json'
    data = json.loads(manifest.read_text())
    cases = {r['id']:r for r in data['cases']}
    original = {}
    results = {}
    for mode, folder, method, cbf in variants:
        cfg = yaml.safe_load((ROOT/'study.yaml').read_text())
        cfg['methods']['M5'].update(method)
        cfg['cbf'].update(cbf)
        resolved = yaml.safe_load((folder/'resolved_config.yaml').read_text())
        selected = resolved.pop('selected')['M5']
        meta = json.loads((folder/'metadata.json').read_text())
        if (selected != list(options(cfg, 'burger', 'M5'))
                or resolved != dict(cfg, robot='burger', nominal='mppi', split=split,
                                    effective_sensing_range=profile.sensor.range)
                or json.loads((folder/'scenarios.json').read_text()) != data
                or meta['manifest_sha256'] != digest(manifest)
                or digest(folder/'profile.yaml') != data['profile_sha256']
                or digest(ROBOTS_DIR/'burger.yaml') != data['profile_sha256']
                or meta['v0_sha256'] != digest(ROBOTS_DIR.parent/profile.base_value)):
            raise ValueError(f'input mismatch in {folder}')
        with (folder/'episodes.csv').open() as f:
            rows = [r for r in csv.DictReader(f) if r['method'] == 'M5']
        check_pairs(rows, data['cases'], ['M5'])
        transitions = {}
        changes = []
        for row in rows:
            name = row['id']
            log = json.loads((folder/'trajectories'/f'{name}_M5.json').read_text())
            check_trace(row, cases[name], log, profile, maps[row['world']]['w'], cfg)
            status = row['status']
            if status not in ('collision', 'reached', 'timeout'):
                raise ValueError(f'unexpected {name} status {status}')
            old = original.setdefault(name, status)
            if old != status:
                transitions.setdefault(old+' -> '+status, []).append(name)
            if mode == 'entry':
                for d in log['decisions']:
                    if len(d['entry_events']) > d['infeasible']:
                        raise ValueError('missing strict failure')
                    for e in d['entry_events']:
                        if not 5.-1e-9 <= e['chosen_mm'] <= e['best_mm']+1e-9:
                            raise ValueError('bad successor margin')
                        changes.append(name)
        results[mode] = dict(status=dict(Counter(r['status'] for r in rows)), transitions=transitions,
                             strict_failures=sum(int(r['cbf_infeasible']) for r in rows),
                             substeps=sum(int(r['cbf_substeps']) for r in rows))
        if mode == 'entry':
            results[mode].update(replacements=len(changes), affected_cases=len(set(changes)))
    return results


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('baseline', 'entry', 'extension'):
        parser.add_argument(key, type=Path)
    args = parser.parse_args()
    print(json.dumps(compare(args.baseline, args.entry, args.extension), indent=2))
