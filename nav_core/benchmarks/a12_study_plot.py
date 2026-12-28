"""Build plots and compact, auditable tables from fixed-grid experiments."""
import argparse
from pathlib import Path
from statistics import median
import matplotlib.pyplot as plt
import numpy as np
from benchmarks import a12_methods_audit as audit, a12_motion as motion
from benchmarks.a12_native import grid, obs, read
from benchmarks.a_theory_validation import digest_array, write_json, sha

BLUE='#2164a6'
GREEN='#007f75'
RED='#bd4729'
INK='#20364a'
plt.rcParams.update({'axes.spines.top':False,'axes.spines.right':False,'font.size':10,
    'text.color':INK,'axes.labelcolor':INK,'axes.titleweight':'bold','axes.titlepad':10})


def save(fig,path):
    fig.savefig(path,dpi=168,bbox_inches='tight',pad_inches=.17)
    plt.close(fig)


def solver(run,work,out):
    for name in ['paired','diagnose','gradient/gradient','support']:
        f=work/(name+'.json')
        (out/f.name).write_bytes(f.read_bytes())
    a=read(out/'paired.json')['rows']
    b=read(out/'diagnose.json')['rows']
    assert len(a)==15 and a.keys()==b.keys()
    details={}
    fig,axes=plt.subplots(1,2,figsize=(11,5.6),sharey=True)
    labels=[]
    for i,(key,d) in enumerate(a.items()):
        meta=read(run/'replay'/(key+'.json'))
        r=[j for j in meta['records'] if j['method']=='M2']
        details[key]={k:dict(ms=median(j[k]['seconds']*1000 for j in r),
                       sweeps=r[0][k]['sweeps'],evaluations=r[0][k]['evaluations']) for k in ['up','down']}
        labels.append(key[4:].replace('qbot_forward','QBot').replace('burger','Burger').replace('_',' '))
        for ax,arms,unit,src in [(axes[0],['low','medium','previous'],'ms',d),
                                 (axes[1],['M4','below_only','above_only'],'sweeps',b[key])]:
            ax.axhline(i,color='#ecf0f3',zorder=0)
            for j,(arm,col,sym) in enumerate(zip(arms,[BLUE,RED,GREEN],['o','^','s'])):
                if arm in src:
                    ax.plot(src[arm][unit]/src['E'][unit],i+.18*(j-1),sym,color=col,ms=5,
                            label=arm.replace('_',' ') if i==1 else None)
    axes[0].set_yticks(range(15),labels)
    axes[0].invert_yaxis()
    for ax,t,xlab in zip(axes,['A    Matched solve time','B    Reference split · diagnostic only'],
                         ['Wall time / E','Jacobi sweeps / E']):
        ax.axvline(1,color=INK,lw=1,ls='--')
        ax.set(title=t,xlabel=xlab,xlim=(.58,1.2))
        ax.legend(loc='upper center',bbox_to_anchor=(.5,-.13),ncol=3,frameon=False,fontsize=9)
    fig.tight_layout()
    save(fig,out/'seeds.png')
    write_json(out/'phases.json',details)
    name='burger_A15'
    g,c,p,_=grid(name)
    f=run/'replay'/'A12_burger_A15_e03.npz'
    meta=read(f.with_suffix('.json'))
    x,y,th=g.axes()
    state=meta['events'][0]['state']
    k=abs(th-state[2]).argmin()
    fig,axes=plt.subplots(1,4,figsize=(12,3.6),sharey=True)
    with np.load(f) as z:
        for ax,m in zip(axes,['M0','M1','M3','M4']):
            assert digest_array(z[m])==meta['hashes'][m]
            w=z[m][:,:,0,k].T
            j=z['M0'][:,:,0,k].T
            ax.contourf(x*p.units.length,y*p.units.length,w,[-1e4,0,1e4],colors=['#bed8eb','#f7fafb'])
            ax.contour(x*p.units.length,y*p.units.length,w,[0],colors=[BLUE],linewidths=1.5)
            ax.contour(x*p.units.length,y*p.units.length,j,[0],colors=[INK],linewidths=.9,linestyles='--')
            ax.plot(*state[:2],marker='o',color=RED,ms=4)
            ax.set(aspect='equal',title=m,xlabel='x (m)')
    axes[0].set_ylabel('y (m)')
    fig.suptitle(f'Burger A15   /   0.20 s   /   heading {th[k]:.3f} rad      •      blue = V ≤ 0     dashed = M0     dot = robot',y=.985)
    fig.subplots_adjust(wspace=.16)
    save(fig,out/'slice.png')
    trials=work/'gradient/trials.json'
    assert sha(trials)==read(out/'gradient.json')['trials_sha']
    bad=[r for r in read(trials) if r['gradient'] and r['h']>=0>r['gradient']['hn']]
    write_json(out/'crossings.json',bad)
    r=next(t for t in bad if t['field']=='A10_burger_A04')
    p=obs.load_profile('burger')
    g=audit.domain(read(obs.BASE/'burger_A04.json'))
    with np.load(run/'frozen'/('A10_burger_A04.npz')) as z:
        field=motion.Field(g,z['M0'])
    fig,ax=plt.subplots(figsize=(8.6,3.5))
    ts=np.linspace(0,.05,251)
    ax.axhline(0,color=INK,linewidth=1)
    ax.axhline(.8*r['h'],color='#798c98',linestyle=':',label='Endpoint target (0.8 h)')
    for key,color in [('step',BLUE),('gradient',RED)]:
        a=r[key]
        states=[p.model.step(np.array(r['state']),np.array(a['command']),t) for t in ts]
        h=field.hj_margin(np.array([obs.model_query(p,x) for x in states]))
        np.testing.assert_allclose(h[-1],a['hn'],atol=1e-12,rtol=0.)
        ax.plot(ts*1000,h,color=color,lw=2.5,label=f"{key.capitalize()}   ω = {a['command'][0]} rad/s")
        if key=='gradient':
            ax.plot(ts*1000,r['h']+(a['gradient_slack']-.2*r['h'])*ts/.05,
                    color=RED,ls='--',label='Tangent at 0 ms for ω = 0')
    ax.set(title='Burger A04   /   ideal geometry   /   stress probe 1',xlabel='Held input (ms)',
           ylabel='Interpolated M0',xlim=(0,50))
    ax.legend(frameon=False,loc='upper center',bbox_to_anchor=(.5,-.18),ncol=2,fontsize=9)
    save(fig,out/'control.png')


def nav(work,out):
    files=sorted((work/'nav').glob('*.json'))
    assert len(files)==16
    entries=[]
    for f in files:
        d=read(f)
        s=d['summary']
        assert d['source']==sha(Path(__file__).with_name('a12_nav_pilot.py'))
        assert s['sign']==0 and s['full']<=1e-10 and s['max_abs']<=1e-8
        assert all(r['boundary']==r['cap']==0 for r in d['checks'])
        jobs=d['jobs']
        s.update(trace=sha(f),solver=d['library'],source=d['source'],bootstrap_ms=d['boot']['seconds']*1000,
                 last=d['queries'][-1],changed=sum('decision' in q and
                 (q['decision']['step'] or {}).get('command')!=(q['decision']['gradient'] or {}).get('command')
                 for q in d['queries']))
        if s['live']:
            s.update(first_publication_ms=jobs[0]['latency_s']*1000,
                     max_publication_ms=max(r['latency_s'] for r in jobs)*1000,
                     max_backlog=max(r['backlog'] for r in jobs),
                     max_used_age_ms=max(q['age'] for q in d['queries'] if q['status']=='available')*1000)
        used=[q for q in d['queries'] if q['status']=='available']
        s.update(min_used_h=min(q['decision']['h'] for q in used),
                 negative_queries=sum(q['decision']['h']<0 for q in d['queries'] if 'decision' in q),
                 step_violations=sum(q['decision'][s['law']]['step_slack']<0 for q in used))
        for i,q in enumerate(d['queries']):
            if i and 'decision' in q and q['decision']['h']<0:
                s['first_negative']=d['queries'][i-1:i+1]
                break
        entries.append(s)
    assert len({(s['case'],s['live'],s['law']) for s in entries})==16
    write_json(out/'feedback.json',entries)
    fig,axes=plt.subplots(1,4,figsize=(12,3.5))
    for ax,name in zip(axes,obs.SELECTED):
        case=next(r for r in obs.load()['cases'] if r['id']==name)
        for box in case['boxes']:
            angle=box.get('yaw',0.)
            c,s=np.cos(angle),np.sin(angle)
            points=np.array([[-1,-1],[1,-1],[1,1],[-1,1]])*box['half']
            pts=points@np.array([[c,s],[-s,c]])+box['center']
            ax.fill(*pts.T,color='#c9d4db')
        h=case['room_half']
        for law,col,style in [('step',BLUE,'-'),('gradient',RED,'--')]:
            run=read(work/'nav'/f'{name}_{law}_0.json')
            path=np.array([case['start']]+[q['state'] for q in run['queries']]+[run['final']])
            ax.plot(*path[:,:2].T,style,color=col,lw=1.9,label=law)
            ax.plot(*path[-1,:2],'x',color=col)
        ax.plot(*case['goal'],'*',color=GREEN,ms=10)
        ax.plot(*case['start'][:2],'o',color=INK,ms=4)
        ax.set(xlim=(-h,h),ylim=(-h,h),aspect='equal',xlabel='x (m)',
               title=name.replace('qbot_forward','QBot').replace('burger','Burger').replace('_',' '))
    axes[0].set_ylabel('y (m)')
    fig.suptitle('Blocking feedback   /   solid = step   /   dashed = gradient   /   dot = start   /   star = goal   /   × = last pose')
    fig.tight_layout()
    save(fig,out/'feedback.png')


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    for k in ['run','work','out']:
        ap.add_argument('--'+k,type=Path,required=True)
    a=ap.parse_args()
    a.out.mkdir(exist_ok=False)
    solver(a.run,a.work,a.out)
    nav(a.work,a.out)
