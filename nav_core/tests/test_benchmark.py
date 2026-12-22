import json

import numpy as np
import pytest
import yaml

from benchmarks.paired import compare
from benchmarks.run import conflict_windows, episode, options
from benchmarks.scenarios import ROOT, Reference, generate, validate_set
from experiments.filter_batch import worlds
from nav_core.robots import load_profile


@pytest.fixture
def config():
    return yaml.safe_load((ROOT / 'v1.yaml').read_text())


@pytest.mark.parametrize('robot', ['burger', 'qbot'])
def test_reference_manifest(robot, config):
    p = load_profile(robot)
    seeds = set()
    starts = set()
    for split in ('dev', 'test'):
        data = json.loads((ROOT / 'scenarios' / f'{robot}_{split}.json').read_text())
        validate_set(data, p, config, split)
        assert len(data['cases']) == (30 if split == 'dev' else 120)
        for case in data['cases']:
            start = tuple(case['start'])
            assert start not in starts
            starts.add(start)
            for key in ['scenario_seed', 'lidar_seed', 'mppi_seed']:
                assert case[key] not in seeds
                seeds.add(case[key])


def test_invalid_goal_and_controls(config):
    p = load_profile('qbot')
    ref = Reference(p, worlds(p)['arena']['w'], config)
    case = json.loads((ROOT/'scenarios/qbot_dev.json').read_text())['cases'][0]
    with pytest.raises(ValueError, match='endpoint'):
        ref.validate(dict(case, goal=[0.7, 0.2]))
    with pytest.raises(ValueError, match='reference'):
        ref.validate(dict(case, reference=[-1]))
    with pytest.raises(ValueError, match='state'):
        ref.validate(dict(case, start=case['start'][:3]))


def test_repeatable_generation(config):
    config['per_family']['dev'] = 1
    profile = load_profile('burger')
    assert generate(profile, config, 'dev') == generate(profile, config, 'dev')


@pytest.mark.parametrize('a,b', [('M2', 'M3'), ('M4', 'M5'), ('M6', 'M7')])
def test_only_repair_changes(config, a, b):
    kind, before = options(config, 'burger', a)
    other, after = options(config, 'burger', b)
    assert kind == other
    assert not before.pop('corners') and after.pop('corners')
    assert after == dict(before, **config['repair'], corner_grouping='cover', corner_warm='value')


def test_conflict_requires_stall_and_modification(config):
    threshold = config['conflict']
    assert conflict_windows([1]*6, [True]*5, 1, threshold) == [0]
    assert not conflict_windows([1]*6, [False]*5, 1, threshold)
    assert not conflict_windows(np.linspace(1, 0, 6), [True]*5, 1, threshold)
    assert not conflict_windows([1]*5, [True]*4, 1, threshold)


def test_cbf_telemetry(config, tmp_path, v0):
    p = load_profile('burger')
    case = json.loads((ROOT/'scenarios/burger_dev.json').read_text())['cases'][0]
    config['t_max'] = 0.4
    result = episode(p, worlds(p)['hj'], case, config, 'mppi', 'M4', v0, tmp_path)
    trace = json.loads(next(tmp_path.glob('*.json')).read_text())['decisions']
    assert result['cbf_substeps'] == 8
    assert sum(t['infeasible'] for t in trace) == result['cbf_infeasible']
    assert all(len(t['commands']) == 4 for t in trace)


def test_paired():
    a = dict(method='M4', id='a', status='reached', time_s=4, path_m=1)
    b = dict(a, method='M5', time_s=3)
    rows = [a, b, dict(a, id='b', status='collision'), dict(b, id='b')]
    result, = compare(rows)
    assert result['joint_arrivals'] == result['collision_before_only'] == result['reached_after_only'] == 1
    assert result['median_delta_time_s'] == -1
    with pytest.raises(ValueError, match='unmatched'):
        list(compare(rows[:-1]))


def test_screen_variants(config):
    from benchmarks.tune import variants

    for robot in ('burger', 'qbot'):
        for stage, n in [('planner', 6), ('range', 2), ('filter', 5)]:
            settings = dict(variants(config, robot, stage))
            assert len(settings) == n and settings.pop('base') == config
            for candidate in settings.values():
                assert candidate['methods'] == config['methods']
                assert candidate['safety'] == config['safety']
                assert candidate['seed'] == config['seed']
                blocks = [(cfg['robots'][robot], cfg['mppi'], cfg['cbf']) for cfg in (config, candidate)]
                changed = [(i, key) for i, (a, b) in enumerate(zip(*blocks))
                           for key in a.keys() | b.keys() if a.get(key) != b.get(key)]
                assert len(changed) == 1
                assert changed[0][0] in ({2} if stage == 'filter' else {0, 1})
    assert config['mppi']['horizon'] == 30


@pytest.mark.parametrize('extra', [['--split', 'test'], ['--limit', '1'], ['--offset', '1']])
def test_indices_dev_only(monkeypatch, tmp_path, extra):
    import sys
    from benchmarks.run import main

    monkeypatch.setattr(sys, 'argv', ['run', '--robot', 'qbot', '--out', str(tmp_path/'run'),
                                      '--indices', '10', *extra])
    with pytest.raises(SystemExit) as error:
        main()
    assert error.value.code == 2
    assert not (tmp_path/'run').exists()


def test_replay_decision(config, tmp_path, v0_4d):
    from benchmarks.diagnose import diagnose

    profile = load_profile('qbot')
    case = json.loads((ROOT/'scenarios/qbot_dev.json').read_text())['cases'][20]
    config.update(robot='qbot', split='dev', nominal='mppi', effective_sensing_range=profile.sensor.range)
    folder = tmp_path/'trajectories'
    folder.mkdir()
    (tmp_path/'resolved_config.yaml').write_text(yaml.safe_dump(config))
    (tmp_path/'scenarios.json').write_text(json.dumps(dict(cases=[case])))
    result = episode(profile, worlds(profile)[case['world']], case, dict(config, t_max=0.2), 'mppi', 'M4', v0_4d, folder)
    info = diagnose(tmp_path, 20, 'M4', 1, audit=True)
    assert info['audit']['periods'] == result['steps'] == 2
    assert info['audit']['infeasible'] == result['cbf_infeasible']
    assert info['cbf']['residual_m'][1] >= -1e-12
    probe = info['stop_vs_reverse']
    for costs in probe['costs'].values():
        assert np.allclose(costs['total'], np.array(probe['geodesic']) + probe['hard'] + costs['soft'])
    with pytest.raises(ValueError, match='outside trace'):
        diagnose(tmp_path, 20, 'M4', 2)


def test_study_report_checks_both_members_of_each_pair():
    from benchmarks.study_report import check_pairs
    cases = [dict(id='a', world='hj'), dict(id='b', world='occluded')]
    rows = [dict(case, method=m) for case in cases for m in ('M4', 'M5')]
    check_pairs(rows[::-1], cases)
    for bad in (rows[:-1], rows + rows[:1], [dict(rows[0], world='arena')] + rows[1:]):
        with pytest.raises(ValueError, match='mismatched'):
            check_pairs(bad, cases)


def test_study_trace_verifies_plant_and_outcome(tmp_path, v0):
    from benchmarks.study_report import check_trace
    p = load_profile('burger')
    cfg = yaml.safe_load((ROOT / 'study.yaml').read_text())
    cfg['t_max'] = .4
    case = json.loads((ROOT / 'scenarios/burger_dev.json').read_text())['cases'][0]
    spec = worlds(p)[case['world']]
    result = episode(p, spec, case, cfg, 'mppi', 'M4', v0, tmp_path)
    log = json.loads(next(tmp_path.glob('*.json')).read_text())
    check_trace(result, case, log, p, spec['w'], cfg)
    with pytest.raises(ValueError, match='terminal'):
        check_trace(dict(result, status='collision'), case, log, p, spec['w'], cfg)
    log['decisions'][0]['commands'][0][0] += .5
    with pytest.raises(ValueError, match='transitions'):
        check_trace(result, case, log, p, spec['w'], cfg)


@pytest.mark.parametrize('method', ['M0', 'M3', 'M7'])
def test_filter_matrix_trace_and_fifo_clock(method, tmp_path, v0):
    from benchmarks.filter_report import window_rows
    from benchmarks.study_report import check_trace
    profile = load_profile('burger')
    cfg = yaml.safe_load((ROOT / 'study.yaml').read_text())
    cfg['t_max'] = profile.ctrl_dt
    case = json.loads((ROOT / 'scenarios/burger_test.json').read_text())['cases'][0]
    spec = worlds(profile)[case['world']]
    row = episode(profile, spec, case, cfg, 'mppi', method, v0, tmp_path)
    trace = json.loads(next(tmp_path.glob('*.json')).read_text())
    check_trace(row, case, trace, profile, spec['w'], cfg)
    jobs = window_rows(row, trace, profile)
    if method == 'M0':
        assert not jobs and 'repairs' not in trace
        assert len(trace['trajectory']) == 11  # one unfiltered control held over ten plant samples
    else:
        assert len(jobs) >= 2
        assert jobs[0]['wait_s'] == 0 and jobs[1]['begin_s'] == jobs[0]['ready_s']
        assert jobs[1]['latency_s'] > jobs[1]['service_s']
        trace['repairs'][1]['begin_s'] = jobs[0]['begin_s']
        with pytest.raises(ValueError, match='FIFO timing'):
            window_rows(row, trace, profile)


def test_failed_witness_still_accounts_for_repairs(tmp_path, v0):
    from benchmarks.filter_report import window_rows
    from benchmarks.study_report import check_trace
    profile = load_profile('burger')
    cfg = yaml.safe_load((ROOT / 'study.yaml').read_text())
    case = json.loads((ROOT / 'scenarios/burger_test.json').read_text())['cases'][12]
    spec = worlds(profile)[case['world']]
    cfg['t_max'] = profile.ctrl_dt
    row = episode(profile, spec, case, cfg, 'mppi', 'M7', v0, tmp_path)
    trace = json.loads(next(tmp_path.glob('*.json')).read_text())
    assert row['status'] == 'init_failed' and not trace['decisions']
    check_trace(row, case, trace, profile, spec['w'], cfg)
    assert len(window_rows(row, trace, profile)) == row['corner_solves'] > 0
