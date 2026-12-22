"""Pair all 36 forward L trials against the frozen Experiment A2 logs."""
import argparse
from collections import Counter
import json
from pathlib import Path


from benchmarks.a_report import events, paired
from benchmarks.a_scenarios import MANIFEST, digest, load, load_profile, scene
from benchmarks.a_sync import config
from benchmarks.study_report import check_trace


def summarize(records):
    transitions = Counter(r['delayed']+' -> '+r['status'] for r in records)
    return dict(transitions=dict(transitions), changed=sum(r['split_s'] is not None for r in records),
                solves=sum(r['corner_solves'] for r in records),
                capped=sum(r['corner_unconverged'] for r in records),
                **{m:sum(r[m] for r in records) for m in ('cbf_infeasible','cbf_substeps','deadline_misses')})


def compare(root, data):
    cfg = config(data)
    p = load_profile('qbot_forward')
    meta = json.loads((root/'sync/resolved.json').read_text())
    provenance = json.loads((root/'inputs.json').read_text())
    if (provenance['manifest'] != digest(MANIFEST) or meta['study'] != cfg
            or provenance != json.loads((root/'sync/inputs.json').read_text())):
        raise ValueError('incompatible baseline and sync runs')
    rows = []
    for c in data['cases']:
        if c['robot'] != p.name or c['world'] != 'L':
            continue
        w = scene(c)['w']
        for ctrl in data['design']['controllers']:
            def checked(folder, method, study):
                path = folder/ctrl/(c['id']+'_'+method+'.json')
                trace = json.loads(path.read_text())
                stats = json.loads(path.with_suffix('.stats.json').read_text())
                if (stats['id'], stats['method']) != (c['id'],method):
                    raise ValueError('episode mismatch')
                check_trace(stats,c,trace,p,w,study,nominal=ctrl)
                return trace, stats
            base, m4 = checked(root, 'M4', data['study'])
            delayed, old = checked(root, 'M5', data['study'])
            sync, row = checked(root/'sync', 'M5', cfg)
            if (row['corner_stale'] or row['model_delay_s'] or row['error']
                    or row['corner_solves'] != len(sync['repairs'])):
                raise ValueError('unexpected synchronous timing')
            timing = events(sync,p,c,w,data['design']['scale'][p.name])
            result = {k:row[k] for k in ['id','status','time_s','corner_solves','corner_unconverged',
                                         'cbf_infeasible','cbf_substeps','corner_s','deadline_misses']}
            result.update(controller=ctrl, M4=m4['status'], delayed=old['status'], delayed_s=old['time_s'],
                          **timing, **paired(base,sync))
            split = None
            for a,b in zip(delayed['decisions'],sync['decisions']):
                if a['state'] != b['state'] or a['nominal'] != b['nominal']:
                    raise ValueError('mismatch before first different action')
                if a['commands'] != b['commands']:
                    split = round(b['t'],8)
                    break
            if split is None and delayed['trajectory'] != sync['trajectory']:
                raise ValueError('unexplained difference')
            result['split_s'] = split
            for key in ('t_physical_trap','t_first_infeasible'):
                when = result[key]
                if when is not None:
                    d = sync['decisions'][int(round(when/p.ctrl_dt))]
                    result[key+'_h_mm'] = d['risk']['h_mm']
            rows.append(result)
    return dict(provenance=provenance, config=meta, records=rows, totals=summarize(rows),
                controllers={ctrl:summarize([r for r in rows if r['controller']==ctrl])
                             for ctrl in data['design']['controllers']})


if __name__=='__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('root', type=Path)
    args = ap.parse_args()
    report = compare(args.root, load())
    (args.root/'sync/summary.json').write_text(json.dumps(report,allow_nan=False,indent=2)+'\n')
    print(report['totals'])
    print(report['controllers'])
