"""Match resident Split against fresh strict ell-start solves for the same 11 additions."""
from pathlib import Path
from statistics import median

from benchmarks import a12_resident as res
from benchmarks.a12_ablate import audit
from benchmarks.a_theory_validation import digest_array, sha, write_json
from fast_brt.a12_resident import Resident


def compare(args,name):
    events,g,c,p,data = res.inputs(args,name)
    checks, rows = {}, []
    for rep in range(4):
        previous = events[0]['key']
        first = data[previous]
        with Resident(args.library,c,first[2],fraction=.5,split=True) as ongoing:
            ongoing.update(first[0])
            for i,e in enumerate(events):
                if previous==e['key']:
                    continue
                previous = e['key']
                item = data[previous]
                # Exclude creation and preloading of the cold device session.
                # Both solver timers include preparation, audits and download.
                with Resident(args.library,c,item[1],fraction=.5) as cold:
                    methods = [('restart',cold),('split',ongoing)]
                    for key,session in (methods if (rep+i)%2 else methods[::-1]):
                        _,w,s = session.update(item[0])
                        if key=='split':
                            assert s['action']=='inherit'
                        else:
                            assert 'up' not in s and s['B']['certified']
                        identity = key+'_'+e['tag']
                        if not rep:
                            checks[identity] = dict(W=digest_array(w),audit=audit(w,item,e,g,c,p))
                        else:
                            assert digest_array(w)==checks[identity]['W']
                            rows.append(dict(rep=rep,tag=e['tag'],method=key,seconds=s['seconds'],
                                             down=s['down']['sweeps']))
    by_tag = {tag:{key:median(r['seconds'] for r in rows
                   if r['method']==key and r['tag']==tag) for key in ('restart','split')}
              for tag in sorted(set(r['tag'] for r in rows))}
    return dict(checks=checks,rows=rows,medians=by_tag,median_s={
        key:median(r[key] for r in by_tag.values()) for key in ('restart','split')})


if __name__=='__main__':
    args = res.acc.parser().parse_args()
    if not __debug__ or args.fraction!=.1:
        raise ValueError('fixed schedules, enable assertions')
    args.out.mkdir(parents=True,exist_ok=False)
    protocol = res.acc.provenance(args)
    protocol.update(schedule=.5,repeats=3,allocation_included=False)
    for f in [Path(__file__),Path(res.__file__),Path('benchmarks/a12_ablate.py'),
              Path('../fast-brt/fast_brt/a12_resident.py')]:
        protocol['inputs'][str(f)] = sha(f)
    write_json(args.out/'protocol.json',protocol)
    for name in args.cases:
        report = compare(args,name)
        print(name,report['median_s'],flush=True)
        write_json(args.out/(name+'.json'),report)
    assert all(sha(f)==h for f,h in protocol['inputs'].items())
    write_json(args.out/'acceptance.json',dict(passed=True,hashes={f.name:sha(f) for f in args.out.iterdir()}))

