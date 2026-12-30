"""Single line-segment library. All geometric arguments in metres, HJ values in model units."""
from argparse import ArgumentParser
from contextlib import ExitStack
from math import ceil
from pathlib import Path
import json

import numpy as np

from benchmarks.a14_cases import Resident, scene_inputs
from benchmarks.a14_sweep import sha, write_json

GROUPS = {'q4': ('xy2','qbot_forward',2,.10,24),
          'q8': ('all','qbot_forward',1,.10,24),
          'burger': ('all','burger',1,.05,20)}
ROOT = Path('outputs/a14-sudden')
SCENES = Path('outputs/a14-heldout/scenes.json')


def examples(group):
    folder,name,refine,_,_=GROUPS[group]
    scenes={c['id']:c for c in json.loads(SCENES.read_text())['cases']}
    for f in sorted((ROOT/folder).glob(name+'_*.json')):
        yield f,scenes[f.stem],refine


def terminal(x,y,length,radius):
    return np.hypot(np.maximum(abs(x)-length/2,0.),y)-radius


def make(out,group,lib):
    _,scene,factor=next(examples(group))
    _,op,p,_,_=scene_inputs(scene,(factor,1,1))
    _,_,_,pitch,count=GROUPS[group]
    L=p.units.length
    nx,ny,nv,nt=op.shape
    step=op.dx*L
    assert op.dy==op.dx and nx==ny
    x=(np.arange(nx)-(nx-1)/2)*step
    k=ceil(40/(op.dt*p.units.time))
    meta=dict(group=group,robot=p.name,shape=list(op.shape),meters=step,theta=op.theta.tolist(),
              speed=op.speeds.tolist(),scale=L,radius=p.footprint_radius,steps=k,dt=op.dt*p.units.time,
              pitch=pitch,count=count,source=sha(Path(__file__)),lib=sha(lib),tables=[])
    out.mkdir(exist_ok=False)
    table=np.lib.format.open_memmap(out/'bank.npy',mode='w+',dtype=np.float32,shape=(count+1,nv,nt,nx,ny))
    with ExitStack() as stack:
        d=Resident(lib,op,32)
        stack.callback(d.close)
        for i in range(count+1):
            plane=terminal(x[:,None],x[None,:],i*pitch,p.footprint_radius)/L
            d.seed(plane)
            d.run(k,3)
            w=d.field()
            assert np.isfinite(w).all() and np.all(w<=plane.astype(np.float32)[:,:,None,None])
            table[i]=w.transpose(2,3,0,1)
            meta['tables'].append(dict(length=i*pitch,delta=float(d.run(1,1)[0])))
    table.flush()
    meta['sha']=sha(out/'bank.npy')
    write_json(out/'meta.json',meta)
    print(group,table.shape,k,'max change',max(t['delta'] for t in meta['tables']),flush=True)


if __name__=='__main__':
    ap=ArgumentParser(description=__doc__)
    ap.add_argument('--src',required=True,type=Path)
    args=ap.parse_args()
    for group in GROUPS:
        make(args.src/group,group,Path('outputs/a14-prev/starts.so'))
