"""Experiment A2. Paired closed-loop runs with modeled asynchronous FIFO publication."""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import json
from pathlib import Path

import numpy as np

from benchmarks.a_scenarios import MANIFEST, digest, load, scene, reference, load_profile, ROBOTS_DIR
from benchmarks.run import episode, options, worker_inputs, write_rows
from benchmarks.study_report import check_trace
from nav_core.safety import make_filter
from fast_brt.corner import find_corners


class Observer:
    """Record query timing without giving the nominal or safety controller any map information."""
    def __init__(self, p, case, cfg, design, v0):
        self.cfg = cfg
        self.radius = .5*design['scale'][p.name]
        self.center = np.asarray(case['focus'])
        self.view = None
        self.p, self.v0 = p, v0
        self.detected = False

    def relevant(self, point):
        return np.linalg.norm(point-self.center) <= self.radius

    def attach(self, gate):
        if gate is not None:
            gate.audit_queries = True

    def record(self, gate, x, t, grid):
        if not self.detected:
            if gate is None:
                # Reconstruct obstacle faces for the unfiltered arm after the decision.
                if self.view is None:
                    kind,kw = options(self.cfg,self.p.name,'M4')
                    self.view = make_filter(self.p,kind,self.v0,**kw)
                model = self.view.scene(x,grid)
                src = self.view
            else:
                model,src = gate.model,gate
            self.detected = any(max(i,j)<src._n_obstacle_faces and self.relevant(np.asarray(pt)*src.units.length)
                                for pt,i,j in find_corners(model.faces))
        if gate is not None:
            for w in gate.model.corners:
                job = w.query_audit
                if job['queried'] and job['first_use_s'] is None:
                    job['first_use_s'] = round(t,8)
        return dict(corner_seen=self.detected)


def execute(task):
    c, controller, method, out, cfg, design = task
    name = c['robot']
    p, _, v0 = worker_inputs(name,load_profile(name).sensor.range)
    spec = scene(c)
    folder = out/controller
    path = folder/(c['id']+'_'+method+'.json')
    stats = path.with_suffix('.stats.json')
    if stats.exists():
        row = json.loads(stats.read_text())
    else:
        observer = Observer(p,c,cfg,design,v0)
        row = episode(p,spec,c,cfg,controller,method,v0,folder,observer=observer)
    if (row['id'],row['world'],row['method']) != (c['id'],c['world'],method):
        raise ValueError('wrong cached episode')
    trace = json.loads(path.read_text())
    check_trace(row,c,trace,p,spec['w'],cfg,nominal=controller)
    if method=='M5':
        jobs=trace['repairs']
        if len(jobs)!=row['corner_solves'] or sum(not j['converged'] for j in jobs)!=row['corner_unconverged']:
            raise ValueError('repair count mismatch')
        for j in jobs:
            used = j['first_use_s']
            if j['queried']!=(used is not None) or (used is not None and used+p.ctrl_dt+1e-7<j['ready_s']):
                raise ValueError('used before FIFO publication')
    if not stats.exists():
        tmp = stats.with_suffix('.tmp')
        tmp.write_text(json.dumps(row,allow_nan=False))
        tmp.replace(stats)
    return row


def inputs(out,data):
    provenance = dict(manifest=digest(MANIFEST), tables={n:digest(ROBOTS_DIR.parent/load_profile(n).base_value)
                                                      for n in data['profiles']})
    for ctrl in data['design']['controllers']:
        (out/ctrl).mkdir(exist_ok=True,parents=True)
    meta = out/'inputs.json'
    if meta.exists() and json.loads(meta.read_text())!=provenance:
        raise ValueError('manifest or table changed, use a new output directory')
    meta.write_text(json.dumps(provenance,indent=2))
    for c in data['cases']:
        r=reference(load_profile(c['robot']),c,data['study'])
        if not np.isclose(r.validate(c),c['reference_m']):
            raise ValueError('bad reference')


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('out',type=Path)
    ap.add_argument('--workers',type=int,default=6)
    ap.add_argument('--smoke',action='store_true')
    args=ap.parse_args()
    data=load()
    inputs(args.out,data)
    design=data['design']
    cases=[c for c in data['cases'] if not args.smoke or c['id'].endswith('A01')]
    tasks=[(c,ctrl,m,args.out,data['study'],design) for c in reversed(cases)
           for ctrl in design['controllers'] for m in reversed(design['methods'])]
    rows={}
    with ProcessPoolExecutor(args.workers) as pool:
        jobs={pool.submit(execute,t):i for i,t in enumerate(tasks)}
        for job in as_completed(jobs):
            row=rows[jobs[job]]=job.result()
            print(len(rows),row['id'],row['nominal'],row['method'],row['status'],row['corner_solves'],flush=True)
    write_rows(args.out/('smoke.csv' if args.smoke else 'episodes.csv'),[rows[i] for i in sorted(rows)])


if __name__=='__main__':
    main()
