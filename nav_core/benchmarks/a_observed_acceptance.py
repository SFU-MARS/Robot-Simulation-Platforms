"""Audit the complete observed-cell A1.1 batch without rerunning the PDE."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def audit(out):
    protocol = json.loads((out/'protocol.json').read_text())
    analysis = json.loads((out/'analysis.json').read_text())
    rows = []
    for name in protocol['selected']:
        record_path = out/(name+'.json')
        r = json.loads(record_path.read_text())
        a = analysis['cases'][name]
        c = r['comparisons']['updated']['interior']
        refs = r['reference']
        baseline = json.loads((out.parent/'a1_detection_free'/(name+'.json')).read_text())
        checks = dict(
            settings_unchanged=r['settings'] == protocol['settings'],
            source_unchanged=all(digest(p) == h for p, h in r['source']['code'].items()),
            same_scan=r['snapshot']['map_state_sha256'] == baseline['snapshot']['map_state_sha256'],
            same_raw_cached_initializer=r['initializer']['raw_sha256'] == baseline['initializer']['raw_sha256'],
            strict_certificate=r['projection']['certified'],
            converged=all(q['converged'] for q in [r['joint_update'], refs['upper'], refs['lower']]),
            full_residual=r['joint_update']['residual_F'] <= 1e-10,
            reference_bracket=refs['bracket_width'] <= 1e-8,
            matched_value=c['max_abs'] <= 1e-8,
            full_state_signs=c['miss'] == 0 and c['extra'] == 0,
            certified_lower_bound=r['below_reference_lower_max'] <= 1e-12,
            saved_obstacle_slice=a['observed_target_nodes_with_positive_updated_value'] == 0,
            runner_passed=r['passed'],
        )
        with np.load(out/(name+'.npz')) as z:
            interior = (slice(1, -1), slice(1, -1))
            checks['saved_slice_cap'] = bool(np.all(z['W_start'] <= z['ell_start']))
            checks['saved_slice_agreement'] = bool(np.max(abs(z['W_start']-z['J_start'])[interior]) <= 1e-8)
        rows.append(dict(id=name, robot=r['robot'], passed=all(checks.values()), checks=checks,
                         max_abs=c['max_abs'], miss=c['miss'], extra=c['extra'],
                         reference_bracket=refs['bracket_width'], residual_F=r['joint_update']['residual_F'],
                         max_sweeps=r['projection']['trace'][-1]['sweeps'], min_sweeps=r['joint_update']['sweeps'],
                         imported_pilot=name in protocol['imported_pilot_results'],
                         record_sha256=digest(record_path),
                         geometry_physical_free_nodes=a['physical_free_target_nodes'],
                         archived_safe_witnesses_rejected=a['safe_trajectory_diagnosis']['rejected']))
    groups = {}
    for robot in ['burger', 'qbot_forward']:
        group = [r for r in rows if r['robot'] == robot]
        groups[robot] = dict(completed=len(group), passed=sum(r['passed'] for r in group),
                            max_abs=max(r['max_abs'] for r in group),
                            max_reference_bracket=max(r['reference_bracket'] for r in group),
                            max_residual_F=max(r['residual_F'] for r in group),
                            miss=sum(r['miss'] for r in group), extra=sum(r['extra'] for r in group))
    result = dict(requested=len(protocol['selected']), completed=len(rows), passed=sum(r['passed'] for r in rows),
                  all_passed=all(r['passed'] for r in rows), groups=groups, cases=rows,
                  inputs=dict(protocol_sha256=digest(out/'protocol.json'), analysis_sha256=digest(out/'analysis.json'),
                              audit_source_sha256=digest(__file__)),
                  scope='Frozen observed geometry, complete positive-speed discrete operator. Full-state sign metrics come from the solver; saved slice checks are additional, not full physical safety. Mixed pilot/batch timings are not a speed benchmark.')
    (out/'acceptance.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps({k:result[k] for k in ['requested', 'completed', 'passed', 'all_passed', 'groups']}, indent=2))
    if not result['all_passed']:
        raise SystemExit('Acceptance failure: '+', '.join(r['id'] for r in rows if not r['passed']))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, default=Path('benchmarks/results/experiment_a/a11_observed_cells_full'))
    audit(parser.parse_args().out)
