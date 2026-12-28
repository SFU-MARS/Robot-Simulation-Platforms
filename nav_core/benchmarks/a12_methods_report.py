"""Aggregate M0--M4 paired experiment. Recheck candidate actions on M0."""
from argparse import ArgumentParser
from collections import defaultdict
from copy import deepcopy
import csv
from pathlib import Path
from statistics import median

import numpy as np

from benchmarks import a12_methods_audit as audit
from benchmarks.a12_methods_audit import obs, native, motion, domain, ARMS
from benchmarks.a_theory_validation import sha, digest_array, write_json
from nav_core.safety.witness import arc_step

OPTIONS = ARMS+['point']


def replay_action(gate, field, x, command):
    """One held action on the reference, without selecting a replacement."""
    z = gate.to_model(x)[None]
    u = np.atleast_1d(gate.control_to_model(command))[None]
    dt = .05/gate.units.time
    if gate.plant_model is None:
        arc_step(z,u[:,0],dt)
    else:
        z = gate.plant_model.step_batch(z,u,dt)
    return float(field.hj_margin(z)[0])


def crosscheck(gate,g,ref,rows):
    field = motion.Field(g,ref)
    for r in rows:
        if 'decisions' not in r:
            continue
        x = np.asarray(r['state'])
        ds = r['decisions']
        h = ds['M0']['h']
        cache = {}
        for arm in OPTIONS:
            a = ds[arm]
            if a['failed']:
                continue
            key = tuple(a['command'])
            if key not in cache:
                cache[key] = replay_action(gate,field,x,key)
            hn = cache[key]
            a['next_on_M0'] = hn
            a['slack_on_M0'] = hn-.8*h
            if arm=='M0':
                assert a['slack_on_M0']>=0


def group_stats(rows):
    valid = [r for r in rows if 'decisions' in r]
    out = {}
    for arm in OPTIONS:
        d = audit.summarize_decisions(rows,arm)
        accepted = [r['decisions'] for r in valid if not r['decisions'][arm]['failed']]
        both = [z for z in accepted if min(z[arm]['h'],z['M0']['h'])>=0]
        d.update(rate_rejected=sum(z[arm]['slack_on_M0']<0 for z in accepted),
                 accepted_both_nonnegative=len(both),
                 rate_rejected_both_nonnegative=sum(z[arm]['slack_on_M0']<0 for z in both),
                 negative_successor=sum(z[arm]['next_on_M0']<0 for z in both),
                 worst_slack=min((z[arm]['slack_on_M0'] for z in accepted),default=None))
        assert d['changed']==d['lost']+d['gained']+d['changed_feasible']
        out[arm] = d
    return out


def metrics(item,name,arm):
    m = item['info']
    records = [r for r in m['records'] if r['method']==arm]
    seconds = [r['seconds'] for r in records] or [0.]
    ms = 1000*median(seconds)
    work = records[0] if records else dict(sweeps=0,sparse=0,evaluations=0)
    assert all(work[k]==v[k] for v in records for k in ('sweeps','evaluations','sparse'))
    # Sum medians as a cost estimate only. Timing intervals are separate.
    prep = 1000*median([x+(0 if arm=='M1' else y) for x,y in item['placement']]) if arm in (
        'M1','M2','M3','M4') else 0.
    s = item['stats'][arm]
    return dict(key=name,stage=m['stage'],robot=m['case'].rsplit('_',1)[0],arm=arm,
                ms=ms,raw_ms=prep,estimated_ms=ms+prep,ms_min=min(seconds)*1000,ms_max=max(seconds)*1000,
                sweeps=work['sweeps'],sparse=work['sparse'],evaluations=work['evaluations'],
                max_sweeps=work.get('up',{}).get('sweeps',0),**s)


def aggregate(items):
    by = defaultdict(list)
    for i in items:
        by[i['arm']].append(i)
    result = dict(geometries=len(by['M0']))
    for arm,rows in by.items():
        d = {k:sum(r[k] for r in rows) for k in ('n','miss','extra','miss_closed','extra_closed',
                                              'negative','evaluations')}
        for k in ('max_abs','full','negative_residual','positive','high','worst_miss','worst_extra'):
            d[k] = max(r[k] for r in rows)
        for k in ('ms','raw_ms','estimated_ms','sweeps','max_sweeps'):
            d[k] = median(r[k] for r in rows)
        d['mae'] = sum(r['mae']*r['n'] for r in rows)/d['n']
        d['matched'] = sum(r['max_abs']<=obs.SETTINGS['max_abs'] and not r['extra'] and
                           not r['miss'] and r['full']<=obs.SETTINGS['residual'] and
                           r['boundary']==r['cap']==0 for r in rows)
        d['under100'] = sum(r['estimated_ms']<100 for r in rows)
        result[arm] = d
    for baseline in ['M2','M0','E']:
        for cost in ['ms','estimated_ms']:
            ratios = []
            for x,y in zip(by[baseline],by['M4']):
                assert x['key']==y['key']
                ratios.append(x[cost]/y[cost])
            result[baseline+'_over_M4_'+cost] = dict(median=median(ratios),wins=sum(r>1 for r in ratios))
    return result


def read_cases(run,out,partial=False):
    data = obs.load()
    items,probes,history = [],[],[]
    details = {}
    for part in ['replay','frozen']:
        folder = run/part
        checks = run/('check_'+part)
        if not partial:
            for path,index in [(folder,'complete.json'),(checks,'manifest.json')]:
                manifest = native.read(path/index)
                assert all(sha(path/key)==h for key,h in manifest['hashes'].items())
            assert manifest['source']==sha(audit.__file__)
            protocol = native.read(folder/'protocol.json')
            assert all(sha(path)==h for path,h in protocol['inputs'].items())
        for path in sorted(checks.glob('A1*.json')):
            if path.stem.endswith('_probes'):
                continue
            item = native.read(path)
            meta = item['info']
            assert meta==native.read(folder/path.name)
            if 'source' in meta:
                assert sha(meta['source'])==meta['source_sha']
                old_frames = native.read(Path(meta['source']))['rectangles']
            old = native.read(obs.BASE/(meta['case']+'.json'))
            p,_,v0 = obs.worker_inputs(old['robot'],obs.load_profile(old['robot']).sensor.range)
            g = native.grid(meta['case'])[0] if part=='replay' else domain(old)
            if 'source' in meta:
                _,_,faces = audit.problem(meta,old,p,v0,data,None)
                before = np.array([np.r_[r['center'],r['half_length'],r['half_width'],r['beta']]
                                   for r in old_frames])
                after = np.array([np.r_[c,hl,hw,b] for c,hl,hw,b in faces.rectangles()])
                assert before.shape==after.shape
                history.append(dict(key=path.stem,**meta['history'],
                                    frame_max_abs=float(np.max(abs(before-after)))))
            cfg = deepcopy(data['study'])
            cfg['safety']['unknown']='free'
            kind,kw = obs.options(cfg,p.name,'M4')
            gate = obs.make_filter(p,kind,v0,**kw)
            rows = native.read(checks/(path.stem+'_probes.json'))
            try:
                with np.load(folder/(path.stem+'.npz')) as f:
                    ref=f['M0']
                    assert digest_array(ref)==meta['hashes']['M0']
                    crosscheck(gate,g,ref,rows)
            finally:
                gate.close()
            if part=='replay':
                tags={e['tag']:e['action'] for e in meta['events']}
                for r in rows:
                    if r['group']=='event':
                        r['action']=tags[r['id']]
            probes.extend(dict(key=path.stem,stage=meta['stage'],**r) for r in rows)
            items.extend(metrics(item,path.stem,arm) for arm in ARMS)
            details[path.stem] = dict(hashes=meta['hashes'],bracket=item['stats']['lower']['max_abs'],
                certified=item['cert']['certified'],faces=item['faces'],placement=item['placement'],
                timings=meta['records'],cbf=item['cbf'])
    if not partial:
        assert len(details)==79 and len(history)==64
        assert all(v['certified'] and v['bracket']<=obs.SETTINGS['bracket'] for v in details.values())
        assert sum(r['stage']=='A12' and r['group']=='event' for r in probes)==24
    write_json(out/'details.json',details)
    write_json(out/'events.json',[r for r in probes if r['stage']=='A12' and r['group']=='event'])
    write_json(out/'history.json',history)
    with (out/'metrics.csv').open('x') as f:
        writer = csv.DictWriter(f,fieldnames=list(items[0]))
        writer.writeheader()
        writer.writerows(items)
    return items,probes,details


def report(run,out,partial=False):
    out.mkdir(exist_ok=False)
    rows,probes,details = read_cases(run,out,partial)
    summary = {'all':aggregate(rows),'max_bracket':max(v['bracket'] for v in details.values())}
    for stage in ['A10','A11','A12']:
        subset = [r for r in rows if r['stage']==stage]
        if not subset:
            continue
        a = summary[stage] = aggregate(subset)
        a['by_robot'] = {k:aggregate([r for r in subset if r['robot']==k])
                         for k in sorted(set(r['robot'] for r in subset))}
        if stage=='A12':
            a['by_case']={k:aggregate([r for r in subset if r['key'].rsplit('_',1)[0]==k])
                          for k in sorted(set(r['key'].rsplit('_',1)[0] for r in subset))}
        for kind in ['event','path','stress','scan']:
            section = [r for r in probes if r['stage']==stage and (r['group']==kind or
                       (kind=='scan' and stage=='A12' and r['group']=='event' and r['action']=='scan'))]
            if section:
                a[kind]=group_stats(section)
    for kind in ['stress','path','event']:
        summary['all'][kind] = group_stats([r for r in probes if r['group']==kind])
    write_json(out/'summary.json',summary)
    sources = [Path(__file__),Path(audit.__file__),Path('benchmarks/a12_methods.py'),
               Path('benchmarks/a12_frozen.py'),Path(motion.__file__),Path('nav_core/safety/cbf_filter.py'),
               Path('../fast-brt/fast_brt/query.py'),Path('../fast-brt/fast_brt/corner_numba.py'),
               Path('../fast-brt/fast_brt/corner.py'),Path('../fast-brt/fast_brt/initializer_certificate.py')]
    write_json(out/'protocol.json',dict(sources={str(p):sha(p) for p in sources},
        solvers={k:native.read(run/k/'protocol.json') for k in ('replay','frozen')},
        runs={k:sha(run/k/'complete.json') for k in ('replay','frozen') if (run/k/'complete.json').exists()},
        checks={k:sha(run/k/'manifest.json') for k in ('check_replay','check_frozen') if (run/k/'manifest.json').exists()},
        cbf=dict(gamma=.2,dt_s=.05,n_w=9,n_a=5,margin=0.,stress_limit=audit.N_EDGE),
        outputs={p.name:sha(p) for p in out.iterdir()}))
    print('Geometries',len(details),'M4 matches',summary['all']['M4']['matched'],flush=True)


if __name__=='__main__':
    ap = ArgumentParser()
    ap.add_argument('--run',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    args = ap.parse_args()
    report(args.run,args.out)
