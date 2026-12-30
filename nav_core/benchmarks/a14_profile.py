"""Profile busy time from CUDA activity timestamps and compare readback sizes."""
from argparse import ArgumentParser
from contextlib import closing
from pathlib import Path
import ctypes as ct
import sqlite3
from time import perf_counter

import numpy as np
from benchmarks.a14_feedback import Resident
from benchmarks.a14_sweep import MODES, inputs, controller, load, prepare, write_json


def bench(args):
    times={}
    for name in ['burger_A09','qbot_forward_A04']:
        g,c,p,_,_=inputs(name)
        planes,rows=load(args.locked,name)
        probe=next((r for r in rows if r['changed'] and r['ref']!=0),next(r for r in rows if r['scan']==1))
        with controller(p) as gate:
            ids=prepare(gate,g,probe)['indices']
        for bits in [64,32]:
            with closing(Resident(args.lib,c.op,bits)) as d:
                plane=planes[probe['scan']]
                full=np.empty(c.op.shape,d.dtype)
                d.seed(plane)
                d.run(128,2)
                np.testing.assert_array_equal(d.nodes(ids),d.field().reshape(-1)[ids])
                costs=dict(full=[],nodes=[],seed=[])
                rng=np.random.default_rng(46)
                for i in range(22):
                    for fetch in rng.permutation(['full','nodes','seed']):
                        t=perf_counter()
                        if fetch=='full':
                            d.call('read_field',d.s,full.ctypes)
                        elif fetch=='nodes':
                            d.nodes(ids)
                        else:
                            d.seed(plane)
                        if i>0:
                            costs[fetch].append(1000*(perf_counter()-t))
                times[f'{name}_{bits}']=dict(scan=probe['scan'],nodes=len(ids),bytes=full.nbytes,
                                            ms=costs)
                # Parse the four consecutive groups of 128 kernels per instance.
                for mode in [4,1,2,3]:
                    d.seed(plane)
                    d.run(128,mode)
    write_json(args.output,times)


def analyze(args):
    with sqlite3.connect(f'file:{args.database}?mode=ro',uri=True) as db:
        rows=db.execute("""SELECT k.start,k.end,strings.value FROM CUPTI_ACTIVITY_KIND_KERNEL k
                        JOIN StringIds strings ON strings.id=k.demangledName
                        WHERE strings.value LIKE '%sweep<%' ORDER BY k.start""").fetchall()
    assert len(rows)==4*5*128,len(rows)
    output={}
    for name in ['burger_A09','qbot_forward_A04']:
        for bits in [64,32]:
            data={}
            del rows[:128]
            for m in [4,1,2,3]:
                group=rows[:128]
                del rows[:128]
                assert all(('double' if bits==64 else 'float') in r[2] for r in group)
                duration=group[-1][1]-group[0][0]
                busy=sum(b-a for a,b,_ in group)
                assert 0<busy<=duration
                data[MODES[m]]=dict(span_ms=duration/1e6,kernel_ms=busy/1e6,
                                    fraction=busy/duration)
            output[f'{name}_{bits}']=data
    write_json(args.output,output)


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    for arg in ['locked','lib','database','output']:
        parser.add_argument('--'+arg,type=Path,required=arg=='output')
    args=parser.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    if args.database:
        analyze(args)
    else:
        bench(args)
