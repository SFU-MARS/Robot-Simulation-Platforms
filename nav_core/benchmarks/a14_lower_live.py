"""Simulation-only opt-in lower halo, point upper and observed-map arc policy."""
import argparse
import json
from pathlib import Path

import numpy as np

from benchmarks.a14_braking import (K, braking, build_simd, compile_lower, costs, lower_box, validate)
from benchmarks.a14_live import Live, controller, drive, scene_inputs, table, lazy_upper, slack
from benchmarks.a14_p0_local import GUARD64


def arc_nominal(p,g,plane,x,goal,nominal):
    """Propose a nominal command only. Full motion checks still use the same gate."""
    angles=np.linspace(-p.model.w_max,p.model.w_max,9)
    up=min(p.model.a_max,(.45-x[3])/2)
    actions=np.vstack([nominal,np.array([(a,w) for a in (-p.model.a_max,-.15,up) for w in angles])])
    dt=np.tile(np.arange(1,21)*.1,len(actions))
    z=p.model.step_batch(np.tile(x,(len(dt),1)),np.repeat(actions,20,axis=0),dt)
    L=p.units.length
    ij=np.rint((z[:,:2]/L-g.lo[:2])/g.dx[:2]).astype(int)
    inside=((ij>=0)&(ij<plane.shape)).all(1)
    gap=np.full(len(dt),-1.)
    gap[inside]=L*plane[tuple(ij[inside].T)]
    clearance=gap.reshape(-1,20).min(1)
    end=z[19::20]
    delta=goal-end[:,:2]
    angle=np.arctan2(delta[:,1],delta[:,0])-end[:,2]
    cost=np.linalg.norm(delta,axis=1)+.27*(1.-np.cos(angle))+5.*np.maximum(.16-clearance,0.)
    cost+=.04*np.sum((actions-nominal)**2,1)
    if clearance[0]>=.16 or np.linalg.norm(x[:2]-goal)<.5:
        return nominal
    return actions[np.argmin(cost)]


class LowerLive(Live):
    def __init__(self,libs,g,op,dyn,point,arm,p,goal):
        super().__init__(libs,g,op,dyn,point,'ell' if arm=='bare' else 'lazy',64)
        self.arm=arm
        self.p=p
        self.goal=np.array(goal)
        self.penalty=None if arm=='bare' else braking(self.low)

    def lower(self,plane,model,ids):
        validate(self.low,plane)
        b=lower_box(self.low,model,ids,self.span,7,4,2)
        data=None if self.penalty is None else costs(self.penalty,plane)
        return self.low.solve(plane,data,None,b,ids,12)[0].astype(float)

    def __call__(self,gate,plane,x,nominal,units):
        request=np.asarray(nominal)
        if self.arm=='arc':
            nominal=arc_nominal(self.p,self.low.g,plane,x,self.goal,request)
        r=super().__call__(gate,plane,x,nominal,units)
        r.update(redirected=not np.array_equal(nominal,request),retied=False)
        if self.arm=='arc' and r['kind']=='positive':
            # Prefer nominal proximity among strictly positive near-ties.
            from benchmarks.a14_live import prepare
            _,w,lo,hi=self.last
            positive=w[1:]@lo-GUARD64
            candidates=np.flatnonzero((positive>0)&(positive>=positive.max()-.001/units.length))
            i=int(candidates[0])
            if i!=r['idx']:
                q=prepare(gate,self.low.g,dict(state=x.tolist(),nominal=r['nominal']))
                r.update(idx=i,cmd=q['actions'][i].tolist(),retied=True,exact=None,
                         next_lower=float(positive[i]),slack=float(slack(lo,hi,w)[0][i]))
        return r


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--maps',type=Path,required=True,nargs='+')
    ap.add_argument('--arms',nargs='+',choices=['bare','brake','arc'],default=['bare','brake','arc'])
    ap.add_argument('--batch',action='store_true')
    a=ap.parse_args()
    from benchmarks.a14_batch_body import Body,BatchedBody
    a.out.mkdir(exist_ok=False)
    base,hi=build_simd(a.out)
    halo=compile_lower(a.out,'halo')
    suite=sum([json.loads(path.read_text()) for path in a.maps],[])
    ref=None
    for j,item in enumerate(suite):
        c,event=item['scene'],item['event']
        g,op,p,v0,_=scene_inputs(c,(2,1,1))
        dyn=v0.dynamics_params
        if ref is None:
            ref=op
            point=table(op,p,dyn,40,K,hi)
            plane=np.zeros(op.shape[:2],dtype='f')
            plane.flags.writeable=False
            lazy_upper(plane,np.zeros(1,dtype='i'),*point)
        assert all(np.array_equal(getattr(ref,k),getattr(op,k)) for k in
                   ('cx','cy','dt','bt','bv','dx','dy','theta','speeds'))
        with controller(p) as gate:
            for arm in np.roll(a.arms,j):
                libs=(base if arm=='bare' else halo,hi)
                live=LowerLive(libs,g,op,dyn,point,arm,p,c['goal'])
                r=drive(live.low,gate,p,c,event,K,False,14,12,limit=.45,live=live,body_type=BatchedBody if a.batch else Body)
                r.update(mode=str(arm),span=64,batch=a.batch)
                f=a.out/(c['id']+'_'+arm+'.json')
                with f.open('x') as fp:
                    json.dump(r,fp,allow_nan=False)
                print(f.stem,r['outcome'],len(r['rows']),r['gap'],flush=True)


if __name__=='__main__':
    main()
