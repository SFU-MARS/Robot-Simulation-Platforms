"""Single-rectangle primitive validation: shift, rotation, export/boundaries."""
import argparse,gc,math
from pathlib import Path
import numpy as np
from fast_brt.primitive_audit import finite_reference,finite_legacy
from fast_brt.theory_reference import MonotoneReference
from fast_brt.query import PrimitiveV0
from benchmarks.a_theory_validation import write_json,sha
from benchmarks.a_scenarios import load_profile
OUT=Path('benchmarks/results/experiment_a/primitive_validation')
ALPHA=20.

def grid(robot,level):
    half=3.2 if robot=='burger' else 2.4
    n=((33,65,129) if robot=='burger' else (25,49,97))[level]
    nv=1 if robot=='burger' else (5,7,11)[level];nt=(24,48,96)[level]
    axes=[np.linspace(-half,half,n),np.linspace(-half,half,n),np.ones(1) if nv==1 else np.linspace(.125,1,nv),np.linspace(-np.pi,np.pi,nt,endpoint=False)]
    dx=axes[0][1]-axes[0][0]
    return axes,MonotoneReference(tuple(map(len,axes)),dx,dx,axes[-1],axes[2],a_max=0 if nv==1 else 1.25)

def terminal(axes,angle=0.,length=0.):
    X,Y=np.meshgrid(axes[0],axes[1],indexing='ij');c,s=np.cos(angle),np.sin(angle)
    pl=np.maximum(abs(c*X+s*Y),np.sqrt(ALPHA)*abs(-s*X+c*Y))-length/2
    return np.broadcast_to(pl[:,:,None,None],tuple(map(len,axes))).copy()

def table(data,axes,robot,T):
    if robot=='burger':
        a=[axes[0],axes[1],axes[3]];d=data[:,:,0,:];params=dict(v=1,wMax=1,uMode='max')
    else:a=axes;d=data;params=dict(aMax=1.25,wMax=1,vMin=.125,vMax=1,uMode='max')
    lo=[x[0] for x in a];hi=[x[-1] for x in a];hi[-1]=np.pi
    return PrimitiveV0(d,lo,hi,list(map(len,a)),[len(a)-1],ALPHA,'linear',T,'dubins_3d' if robot=='burger' else 'dubins_4d',params,edge_margin=0.)

def query(tab,states,angle=0.,shift=0.):
    pts=states.copy();c,s=np.cos(angle),np.sin(angle)
    pts[:,0]=c*states[:,0]+s*states[:,1];pts[:,1]=-s*states[:,0]+c*states[:,1];pts[:,-1]-=angle
    assert np.max(abs(pts[:,:2]))<=tab.reliable.min()+1e-10
    return tab.interpolate(tab.data,pts)-shift

def metrics(W,R):
    d=W-R
    return dict(samples=W.size,max_abs=float(abs(d).max()),mean_abs=float(abs(d).mean()),min_difference=float(d.min()),max_difference=float(d.max()),miss=int(((W>=0)&(R<0)).sum()),extra=int(((W<0)&(R>=0)).sum()),miss_robust=int(((W>=0)&(R < -1e-7)).sum()),extra_robust=int(((W<0)&(R>1e-7)).sum()))

def meta(axes,op,T):
    return dict(shape=list(op.shape),dx=op.dx,dtheta=2*np.pi/op.shape[-1],speeds=axes[2].tolist(),half=float(axes[0][-1]),horizon=T)

def p1(robot):
    axes,op=grid(robot,1);T=1. if robot=='burger' else .8
    ell=terminal(axes);V,st=finite_reference(ell,op,T);rows=[];pics={}
    for L in [.4,1.,2.]:
        D,sd=finite_reference(ell-L/2,op,T);U=V-L/2;m=metrics(U,D);assert m['max_abs']<1e-12
        rows.append(dict(length=L,comparison=m,solve=sd));k=op.shape[-1]//4;v=op.shape[2]//2
        pics['reuse_'+str(L)]=U[:,:,v,k];pics['direct_'+str(L)]=D[:,:,v,k]
    np.savez_compressed(OUT/(robot+'_p1.npz'),x=axes[0],y=axes[1],**pics)
    write_json(OUT/(robot+'_p1.json'),dict(robot=robot,grid=meta(axes,op,T),V0_solve=st,lengths=rows,boundary='Terminal Dirichlet also shifts by -L/2.'))
    print('P1',robot,rows,flush=True)

def p2(robot,levels):
    import json
    T=1. if robot=='burger' else .8;L=1.;records=[]
    xy=np.linspace(-1.2,1.2,49);va=np.ones(1) if robot=='burger' else np.array([.125,.5625,1.]);th=np.linspace(-np.pi,np.pi,24,endpoint=False)
    ca=[xy,xy,th] if robot=='burger' else [xy,xy,va,th]
    states=np.stack(np.meshgrid(*ca,indexing='ij'),axis=-1).reshape(-1,len(ca));shape=tuple(map(len,ca))
    for level in levels:
        axes,op=grid(robot,level);ell0=terminal(axes);V,sv=finite_reference(ell0,op,T);tv=table(V,axes,robot,T)
        for deg in [0,37,90]:
            name=robot+'_p2_h'+str(level)+'_a'+str(deg);dest=OUT/(name+'.json')
            if dest.exists():records.append(json.loads(dest.read_text()));continue
            angle=np.deg2rad(deg);ell=terminal(axes,angle,L);D,sd=finite_reference(ell,op,T);dt=table(D,axes,robot,T)
            direct=query(dt,states);reuse=query(tv,states,angle,L/2)
            J,sj=op.solve(ell,ell,tol=1e-8,mode='full_f');assert sj['converged']
            it=np.flatnonzero(abs(axes[0])<=1.2+1e-10)
            na=[axes[0][it],axes[1][it],axes[3]] if robot=='burger' else [axes[0][it],axes[1][it],axes[2],axes[3]]
            ns=np.stack(np.meshgrid(*na,indexing='ij'),axis=-1).reshape(-1,len(na));U=query(tv,ns,angle,L/2)
            r=J[it[:,None],it[None,:]].ravel();e=ell[it[:,None],it[None,:]].ravel();cap=np.minimum(U,e)
            order=dict(min_U_minus_J=float((cap-r).min()),below_J_1e4=int((cap-r < -1e-4).sum()),below_terminal_min=int((cap<ell.min()-1e-12).sum()),min_terminal_grid=float(ell.min()),min_terminal_continuous=-L/2,samples=cap.size)
            xs,ys=np.meshgrid(xy,xy,indexing='ij');args=[xs.ravel(),ys.ravel()]
            if robot!='burger':args.append(np.full(xs.size,.5625))
            args.append(np.full(xs.size,angle-np.pi/2));ss=np.column_stack(args)
            np.savez_compressed(OUT/(name+'.npz'),x=xy,y=xy,reuse=query(tv,ss,angle,L/2).reshape(xs.shape),direct=query(dt,ss).reshape(xs.shape),angle=angle,length=L,common_reuse=reuse.reshape(shape),common_direct=direct.reshape(shape))
            m=metrics(reuse,direct);result=dict(robot=robot,angle=deg,level=level,length=L,grid=meta(axes,op,T),V0_solve=sv,direct_solve=sd,stationary_solve=sj,comparison=m,ordering=order,sampling='Common XY [-1.2,1.2] step .05; theta 24; QBot v [.125,.5625,1]. No fallback. Ordering on native ROI after terminal cap, J tol 1e-8.')
            write_json(dest,result);records.append(result);print('P2',name,m,'ordering',order,flush=True)
            del D,J,dt,ell,U;gc.collect()
        del V,tv,ell0;gc.collect()
    write_json(OUT/(robot+'_p2.json'),dict(cases=records))

def p3_boundaries(robot):
    axes,op=grid(robot,1);T=2. if robot=='burger' else 1.6;L=1.;ell=terminal(axes);records=[];pics={}
    modes=[(True,True),(False,True),(True,False),(False,False)] if robot!='burger' else [(True,True),(False,True)]
    for xy,speed in modes:
        key=('fixed' if xy else 'ghost')+'_'+('constrained' if speed else 'ghost')
        A,sa=finite_legacy(ell,axes,op.a_max,op.w_max,T,xy_fixed=xy,speed_constrained=speed)
        D,sd=finite_legacy(ell-L/2,axes,op.a_max,op.w_max,T,xy_fixed=xy,speed_constrained=speed)
        m=metrics(A-L/2,D)
        records.append(dict(mode=key,V0_solve=sa,direct_solve=sd,comparison=m,interior=metrics((A-L/2)[2:-2,2:-2],D[2:-2,2:-2]),speed_slices={str(v):metrics((A-L/2)[:,:,v],D[:,:,v]) for v in [0,op.shape[2]//2,op.shape[2]-1]}))
        pics[key+'_reuse']=(A-L/2)[:,:,op.shape[2]//2,op.shape[-1]//4];pics[key+'_direct']=D[:,:,op.shape[2]//2,op.shape[-1]//4]
        print('P3 boundary',robot,key,m,flush=True)
    np.savez_compressed(OUT/(robot+'_p3_boundary.npz'),x=axes[0],y=axes[1],**pics)
    write_json(OUT/(robot+'_p3_boundary.json'),dict(robot=robot,grid=meta(axes,op,T),length=L,cases=records))

def p3_export(robot,modes):
    import json
    path=Path('..')/load_profile(robot).base_value;tab=PrimitiveV0.load(path)
    axes=[tab.lo[i]+np.arange(tab.n[i])*tab.dx[i] for i in range(tab.dims)]
    if robot=='burger':axes.insert(2,np.ones(1))
    ell=terminal(axes);ref=tab.data[:,:,None,:] if robot=='burger' else tab.data;T=tab.horizon;shape=ell.shape;rows=[]
    ix=np.flatnonzero(abs(axes[0])<=1.2+1e-10)
    for mode in modes:
        dest=OUT/(robot+'_p3_export_'+mode+'.json')
        if dest.exists():rows.append(json.loads(dest.read_text()));continue
        A,st=finite_legacy(ell,axes,0 if robot=='burger' else 1.25,1,T,xy_fixed=mode=='reference',speed_constrained=mode!='legacy')
        data=dict(robot=robot,mode=mode,source=str(path),sha256=sha(path),export_meta=tab.meta,shape=list(shape),solve=st,comparison=metrics(A,ref),roi=metrics(A[ix[:,None],ix[None,:]],ref[ix[:,None],ix[None,:]]),speed_slices={str(v):metrics(A[ix[:,None],ix[None,:],v],ref[ix[:,None],ix[None,:],v]) for v in [0,shape[2]//2,shape[2]-1]})
        np.savez_compressed(OUT/(robot+'_p3_export_'+mode+'.npz'),x=axes[0],y=axes[1],local=A[:,:,shape[2]//2,shape[-1]//4],odp=ref[:,:,shape[2]//2,shape[-1]//4])
        write_json(dest,data);rows.append(data);print('P3 export',robot,mode,data['comparison'],data['roi'],flush=True)
        del A;gc.collect()
    write_json(OUT/(robot+'_p3_export.json'),dict(cases=rows))

def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--stage',choices=['p1','p2','p3_boundary','p3_export'],required=True)
    ap.add_argument('--robots',nargs='+',default=['burger','qbot_forward']);ap.add_argument('--levels',nargs='+',type=int,default=[0,1,2]);ap.add_argument('--modes',nargs='+',default=['legacy','speed_only','reference']);a=ap.parse_args();OUT.mkdir(parents=True,exist_ok=True)
    for r in a.robots:
        if a.stage=='p1':p1(r)
        elif a.stage=='p2':p2(r,a.levels)
        elif a.stage=='p3_boundary':p3_boundaries(r)
        else:p3_export(r,a.modes)
    sources=[Path(__file__),Path('../fast-brt/fast_brt/primitive_audit.py'),Path('../fast-brt/fast_brt/theory_reference.py'),Path('../fast-brt/fast_brt/query.py'),Path('../fast-brt/fast_brt/corner_numba.py')]
    write_json(OUT/'provenance.json',dict(date='2026-12-23',sources={str(p):sha(p) for p in sources}))
if __name__=='__main__':main()
