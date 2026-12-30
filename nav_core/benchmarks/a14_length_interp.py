"""Offline archive comparison on the original sudden-discovery states and controls."""
from argparse import ArgumentParser
from contextlib import ExitStack
import ctypes as ct
import json
from math import ceil
from pathlib import Path
from time import perf_counter

import numpy as np

from benchmarks.a14_capsule_bank import GROUPS, examples
from benchmarks.a13_timing import obs
from benchmarks.a14_cases import scene_inputs, Resident
from benchmarks.a14_starts import pick
from benchmarks.a14_sweep import controller, prepare, write_json
from benchmarks.a14_sweep import sha


def read(path):
    return json.loads(path.read_text())


def segments(box):
    # Each call needs only the measured center, tangent angle and length of one physical side.
    # The fixture provides all four. Never extend the endpoints by the robot radius.
    c,s=np.cos(box.yaw),np.sin(box.yaw)
    normals=np.array([[c,s],[-s,c]])
    return [(np.array(box.center)+sgn*box.half[1-i]*normals[1-i],
             box.yaw+i*np.pi/2,2*box.half[i]) for i in (0,1) for sgn in (-1,1)]


def encode(faces,origin,step,da,pitch,count):
    result=[]
    for mid,angle,length in faces:
        if not 0<=length<=count*pitch:
            raise ValueError('outside length library')
        result.append([*((mid-origin)/step),np.cos(angle),np.sin(angle),(-angle%(2*np.pi))/da,length/pitch])
    params=np.array(result,dtype=np.float32).reshape(-1,6)
    if len(params)>4 or not np.isfinite(params).all():
        raise ValueError('invalid placement')
    return params


class Bank:
    def __init__(self,root,lib):
        self.meta=m=read(root/'meta.json')
        self.tables=np.load(root/'bank.npy',mmap_mode='r')
        nx,ny,nv,nt=m['shape']
        assert self.tables.shape==(m['count']+1,nv,nt,nx,ny) and self.tables.dtype==np.float32
        assert self.tables.flags.c_contiguous and sha(root/'bank.npy')==m['sha']
        self.dll=ct.CDLL(str(lib.resolve()))
        self.dll.upload_bank.restype=self.dll.insert_capsules.restype=ct.c_char_p
        self.dll.release_bank.restype=None
        self.ptr=ct.c_void_p()
        status=self.dll.upload_bank(ct.byref(self.ptr),nx,ny,nv,nt,m['count']+1,self.tables.ctypes)
        if status:
            self.close()
            raise RuntimeError(status.decode())

    def insert(self,d,old,f):
        d.dll.insert_capsules.restype=ct.c_char_p
        d.call('insert_capsules',d.s,old.s,self.ptr,len(f),f.ctypes)

    def close(self):
        self.dll.release_bank(self.ptr)


def validate(bank,plane,old,d,faces,origin,step,op):
    """Direct FP64 coordinate transforms and NumPy interpolation on sampled FP32 nodes."""
    rng=np.random.default_rng(17)
    ix,iy,iv,it=[rng.integers(0,n,5000) for n in op.shape]
    ix[:4]=[0,1,op.shape[0]-2,op.shape[0]-1]
    inner=(ix>0)&(iy>0)&(ix<op.shape[0]-1)&(iy<op.shape[1]-1)
    xy=np.stack([ix,iy],1)*step+origin
    expected=plane[ix,iy].astype(float)
    prev=old.field()[ix,iy,iv,it]
    expected[inner]=np.minimum(expected,prev)[inner]
    _,_,nt,nx,ny=bank.tables.shape
    for mid,angle,length in faces:
        c,s=np.cos(angle),np.sin(angle)
        loc=(xy-mid)@np.array([[c,-s],[s,c]])/step+np.array([nx-1,ny-1])/2
        keep=inner & (loc>=0).all(1) & (loc<=[nx-1,ny-1]).all(1)
        coords=np.column_stack([np.full(len(iv),length/bank.meta['pitch']),it-angle*nt/(2*np.pi),loc])
        a=np.floor(coords).astype(int)
        weights=coords-a
        val=np.zeros(len(iv))
        for bits in np.ndindex(2,2,2,2):
            k,t,x,y=(a+bits).T
            w=np.prod(np.where(bits,weights,1-weights),axis=1)
            val+=w*bank.tables[np.clip(k,0,bank.meta['count']),iv,t%nt,np.clip(x,0,nx-1),np.clip(y,0,ny-1)]
        expected[keep]=np.minimum(expected,val)[keep]
    actual=d.field()[ix,iy,iv,it]
    np.testing.assert_allclose(actual,expected,rtol=0,atol=2e-5)
    return float(np.max(abs(actual-expected)))


def score(values,refs,e):
    z=dict(critical=0,easy=0,kept=0,fails=0,unsafe=0,blocked=0,extra=0,
           critical_blocked=0,easy_blocked=0,critical_nonpositive=0)
    for v,(h,ref) in zip(values,refs):
        a=pick(v,e)
        z['blocked']+=a<0
        if ref==0:
            z['easy']+=1
            z['extra']+=a>0
            z['easy_blocked']+=a<0
        else:
            z['critical']+=1
            z['critical_blocked']+=a<0
            z['kept']+=a==0
            ok=(h[1:]-e>=.8*(h[0]-e)).any()
            z['fails']+=bool(a>=0 and (h[1+a]-e<.8*(h[0]-e) if ok else h[1+a]<h[1:].max()-.01))
            z['unsafe']+=bool(a>=0 and h[1+a]<=0)
            z['critical_nonpositive']+=bool(a>=0 and v[1+a]<=0)
    return z


def run_case(path,case,factor,bank,lib):
    original=read(path)
    g,op,p,v0,_=scene_inputs(case,(factor,1,1))
    m=bank.meta
    L=p.units.length
    r=p.footprint_radius
    assert p.name==m['robot'] and L==m['scale'] and r==m['radius'] and np.isclose(op.dx*L,m['meters'])
    np.testing.assert_array_equal(op.theta,m['theta'])
    np.testing.assert_array_equal(op.speeds,m['speed'])
    boxes=obs.scene(case)['w'].boxes
    new=original['box']
    xy=np.stack(np.meshgrid(*g.axes()[:2],indexing='ij'),-1).reshape(-1,2)*L
    def plane(ids):
        return ((np.min([boxes[i].distance(xy) for i in ids],0)-r)/L).reshape(op.shape[:2]).astype(np.float32)
    rest=plane([i for i in range(len(boxes)) if i!=new])
    one=plane([new])
    now=np.minimum(rest,one)
    full=ceil(40/(op.dt*p.units.time))
    assert full==m['steps']
    budgets=[int(key.split('_')[1]) for key in original['arms'] if key.startswith('prev_')]
    e=.04/L
    sides=segments(boxes[new])
    origin=g.lo[:2]*L
    def pack():
        return encode(sides,origin,m['meters'],g.dx[-1],m['pitch'],m['count'])
    params=pack()
    output=dict(case=path.stem,source=sha(path),reference_steps=full,arms={},timing=[],delta={})
    with ExitStack() as stack, controller(p) as gate:
        d,old,ideal=[Resident(lib,op,32) for _ in range(3)]
        for f,ell,label in ((d,now,'new'),(old,rest,'old'),(ideal,one,'box')):
            stack.callback(f.close)
            f.seed(ell)
            f.run(full-1,3)
            output['delta'][label]=float(f.run(1,1)[0])
        d.dll.lower_field.restype=ct.c_char_p
        qs=[prepare(gate,g,dict(state=x[:-1],nominal=[0.]*p.model.n_control)) for x in original['states']]
        ids,inv=np.unique(np.concatenate([q['indices'] for q in qs]),return_inverse=True)
        chunks=np.split(inv,np.cumsum([len(q['indices']) for q in qs])[:-1])
        def sample(field):
            # Small readbacks only. Use the same dot product and candidate order as the archive.
            nodes=np.concatenate([field.nodes(ids[j:j+2048]) for j in range(0,len(ids),2048)]).astype(float)
            return [q['w']@nodes[idx] for q,idx in zip(qs,chunks)]
        refs=[(h,pick(h,e)) for h in sample(d)]
        assert all(h[0]>0 and ref>=0 for h,ref in refs)
        assert all(pick(h,e)==0 for h in sample(old))
        for arm in ('prev','ideal','capsule'):
            d.seed(now)
            bank.insert(d,old,params if arm=='capsule' else params[:0])
            if arm=='ideal':
                d.call('lower_field',d.s,ideal.s)
            if arm=='capsule':
                output['interpolation_error']=validate(bank,now,old,d,sides,origin,m['meters'],op)
            done=0
            for k in budgets:
                if k>done:
                    d.run(k-done,3)
                done=k
                stats=score(sample(d),refs,e)
                output['arms'][arm+'_'+str(k)]=stats
                if arm!='capsule':
                    prior=original['arms'][arm+'_'+str(k)]
                    assert all(stats[key]==v for key,v in prior.items()),(path,arm,k,prior,stats)
        n=64 if factor==2 else 32
        # Each timing starts with the previous field and the V0 library already resident.
        for rep in range(6):
            for arm in (('prev','capsule') if rep%2 else ('capsule','prev')):
                start=perf_counter()
                d.seed(now)
                if arm=='prev':
                    d.dll.reuse_field.restype=ct.c_char_p
                    d.call('reuse_field',d.s,old.s)
                else:
                    bank.insert(d,old,pack())
                a=perf_counter()
                d.run(n,3)
                if rep:
                    output['timing'].append(dict(arm=arm,steps=n,init_ms=(a-start)*1e3,solve_ms=(perf_counter()-a)*1e3))
    return output


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('--src',type=Path,required=True)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--groups',nargs='+',default=list(GROUPS))
    parser.add_argument('--limit',type=int)
    args=parser.parse_args()
    args.out.mkdir(exist_ok=False)
    lib=args.src/'capsule_fixed.so'
    for group in args.groups:
        bank=Bank(args.src/group,lib)
        try:
            for i,(path,case,factor) in enumerate(examples(group)):
                if args.limit and i>=args.limit:
                    break
                data=run_case(path,case,factor,bank,lib)
                write_json(args.out/group/path.name,data)
                print(group,i+1,path.stem,data['arms']['capsule_64']['fails'],data['interpolation_error'],flush=True)
        finally:
            bank.close()
