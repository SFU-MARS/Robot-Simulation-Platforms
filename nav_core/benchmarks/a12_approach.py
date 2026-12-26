"""Longer approach to the obstacle region on the same Burger A09 domain."""
from pathlib import Path
import numpy as np

from benchmarks import a12_motion as motion
from benchmarks.a_theory_validation import sha, write_json


def main():
    ap = motion.acc.parser()
    ap.add_argument('--reference',required=True,type=Path)
    ap.set_defaults(cases=['burger_A09'], phase=40, scans=40)
    args = ap.parse_args()
    if not __debug__ or args.cases!=['burger_A09'] or args.fraction!=.1:
        raise ValueError('fixed A09 experiment only')
    name = args.cases[0]
    g,_,p,_ = motion.native.grid(name)
    case = next(r for r in motion.ol.obs.load()['cases'] if r['id']==name)
    start = np.array(case['start'])
    traj = np.array([p.model.step(start,[0.],k/100.) for k in range(401)])
    world = motion.ol.obs.scene(case)['w']
    clearance = float(np.min(world.distance(traj[:,:2]))-p.footprint_radius)
    assert clearance>0 and all(g.contains(z[:2]/p.units.length,2*g.dx[0])[0] for z in traj)
    args.out.mkdir(parents=True,exist_ok=False)
    protocol = motion.acc.provenance(args)
    protocol.update(scans=args.scans,phase_ms=args.phase,query_ms=50,scan_ms=100,
                    min_sampled_nominal_clearance_m=clearance,method='split50')
    for f in [Path(__file__),Path(motion.__file__),Path(motion.ol.__file__),args.reference,
              Path('benchmarks/a12_frontend.py'),Path('nav_core/safety/cbf_filter.py')]:
        protocol['inputs'][str(f)]=sha(f)
    write_json(args.out/'protocol.json',protocol)
    motion.run(args,name)
    assert all(sha(f)==h for f,h in protocol['inputs'].items())
    write_json(args.out/'acceptance.json',dict(numerical=True,hashes={f.name:sha(f) for f in args.out.iterdir()}))


if __name__=='__main__':
    main()

