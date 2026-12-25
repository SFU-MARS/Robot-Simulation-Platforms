"""Reload fields, audit certificate inheritance, and report A1.2 costs; no PDE solves."""
import argparse
from decimal import Decimal, localcontext
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from benchmarks.a12_certificate_reuse import OUT, BASE, SELECTED, setup, evaluate, baseline_fields, model_query
from benchmarks.a_theory_validation import sha, digest_array, write_json
from benchmarks.a_scenarios import load_profile
from fast_brt.certificate_reuse import CertificateOperator


def decimal_audit(W,ell,op,seed=31225):
    """Sample the original real stored-coefficient F using 80-digit arithmetic."""
    rng=np.random.default_rng(seed);d=Decimal.from_float;n=64
    with localcontext() as ctx:
        ctx.prec=80
        for _ in range(n):
            x=int(rng.integers(1,op.shape[0]-1));y=int(rng.integers(1,op.shape[1]-1))
            v=int(rng.integers(op.shape[2]));t=int(rng.integers(op.shape[3]));nt=op.shape[3]
            ax,ay,bt,bv=map(d,[abs(op.cx[v,t]),abs(op.cy[v,t]),op.bt,op.bv])
            value=((Decimal(1)-ax-ay-bt-bv)*d(W[x,y,v,t])
                +ax*d(W[x+(-1 if op.cx[v,t]<0 else 1),y,v,t])
                +ay*d(W[x,y+(-1 if op.cy[v,t]<0 else 1),v,t])
                +bt*d(max(W[x,y,v,(t-1)%nt],W[x,y,v,(t+1)%nt]))
                +bv*d(max(W[x,y,max(0,v-1),t],W[x,y,min(op.shape[2]-1,v+1),t])))
            assert min(d(ell[x,y,v,t]),value)<=d(W[x,y,v,t])
    return n


def report(out):
    protocol=json.loads((out/'protocol.json').read_text())
    for key in ['source_sha256','base_source_sha256','input_sha256']:
        assert all(sha(p)==s for p,s in protocol[key].items()),key
    assert all(sha(Path('..')/load_profile(n).base_value)==s for n,s in protocol['assets'].items())
    accepted=[];summaries=[]
    for name in SELECTED:
        trace=json.loads((out/(name+'_sparse_trace.json')).read_text())
        assert trace['complete'] and trace['all_passed'] and trace['protocol_signature']==protocol['signature']
        original=json.loads((BASE/(name+'_trace.json')).read_text())['events']
        _,_,profile,_,g,op,_=setup(name)
        previous=old_ell=None;fields={};events=[]
        with np.load(BASE/(name+'_slices.npz')) as slices:
            for i,r in enumerate(trace['events']):
                target=original[0] if r['synthetic_deletion'] else original[i]
                state=original[-1] if r['synthetic_deletion'] else original[i]
                ell=np.broadcast_to(slices['ell_'+str(target['event'])][:,:,None,None],op.shape).copy()
                (archived,J,low),_=baseline_fields(name,target)
                prefix=out/(name+'_'+r['tag']+'_sparse')
                saved=json.loads(prefix.with_suffix('.json').read_text());assert saved==r
                assert sha(prefix.with_suffix('.npz'))==r['arrays_sha256']
                with np.load(prefix.with_suffix('.npz')) as z:W=z['W']
                assert digest_array(W)==r['W_sha256'] and digest_array(ell)==r['ell_sha256']
                assert digest_array(archived if previous is None else previous)==r['identity']['seed']
                c=CertificateOperator(op,r['lower_anchor'])
                audit=evaluate(W,ell,J,low,op,c,g,model_query(profile,np.array(state['state_physical'])))
                assert audit['passed']
                if r['action']=='inherit_additions':
                    assert np.all(ell<=old_ell) and r['stats']['max_sweeps']==0
                    _,cert=c.inherit_additions(previous,old_ell,ell)
                    assert cert['certified']
                elif r['action']=='exact_field_reuse':
                    assert np.array_equal(W,fields[r['problem_sha256']])
                elif r['action']=='recertify':
                    assert np.any(ell>old_ell) and r['stats']['max_sweeps']>0
                n=decimal_audit(W,ell,op)
                events.append(dict(tag=r['tag'],action=r['action'],**audit,decimal_samples=n))
                previous=W;old_ell=ell;fields[r['problem_sha256']]=W
        accepted.append(dict(case=name,events=events,passed=True))
        additions=[r for r in trace['events'] if r['action']=='inherit_additions']
        old=json.loads((BASE.parent/'a12_warm_update'/(name+'_sparse.json')).read_text())['events']
        old=[r for r in old if r['action']=='warm_update' and not r['synthetic_deletion']]
        assert [r['tag'] for r in old]==[r['tag'] for r in additions]
        phase=lambda r,p:r['stats'][p]
        summaries.append(dict(case=name,events=len(events),addition_updates=len(additions),
            new_seconds_median=float(np.median([r['stats']['seconds'] for r in additions])),
            previous_seconds_median=float(np.median([r['warm']['stats']['seconds'] for r in old])),
            conversion_seconds=trace['events'][0]['stats']['seconds'],
            inherited_original_v0_seconds=trace['events'][0]['original_actual_v0_seconds_inherited'],
            deletion_seconds=trace['events'][-1]['stats']['seconds'],
            deletion_max_sweeps=trace['events'][-1]['stats']['max_sweeps'],
            max_abs=max(e['comparison']['max_abs'] for e in events),
            max_residual=max(e['residual_F'] for e in events),
            update_node_evaluations=sum(phase(r,'min')['evaluations'] for r in additions),
            previous_update_node_evaluations=sum(r['warm']['stats'][p]['evaluations'] for r in old for p in ['max','min']),
            mean_min_evaluated_fraction=float(np.mean([phase(r,'min')['mean_evaluated_fraction'] for r in additions])),
            original_max_sweeps=[r['warm']['stats']['max']['sweeps'] for r in old],
            inherited_max_sweeps=[r['stats']['max_sweeps'] for r in additions],
            full_sparse_checked_events=sum('full_sparse_bitwise' in r['checks'] for r in trace['events']),
            legacy_check_failures=sum(not e['legacy_outward_check']['certified'] for e in events)))
    acceptance=dict(all_passed=True,cases=accepted,source_sha256=sha(__file__),protocol_signature=protocol['signature'])
    write_json(out/'acceptance.json',acceptance)
    fig,axes=plt.subplots(1,2,figsize=(13,5.4));x=np.arange(4);width=.36
    for j,(key,label,color) in enumerate([('previous_seconds_median','Previous sparse max + min','#186a86'),
                                        ('new_seconds_median','Preserved certificate + sparse min','#8d329e')]):
        bars=axes[0].bar(x+(j-.5)*width,[r[key] for r in summaries],width,label=label,color=color)
        axes[0].bar_label(bars,fmt='%.2f',fontsize=8,padding=3)
    axes[0].set(yscale='log',ylabel='Median solver time (s)',title='Changed scans; conversion excluded')
    axes[0].set_ylim(.07,max(r['new_seconds_median'] for r in summaries)*2.)
    axes[0].axhline(.1,color='#b7313c',ls='--',lw=1,label='0.1 s simulated scan period');axes[0].legend(fontsize=8)
    ratio=[r['update_node_evaluations']/r['previous_update_node_evaluations'] for r in summaries]
    bars=axes[1].bar(x,ratio,color='#d56b1c');axes[1].bar_label(bars,fmt='%.2f',padding=3)
    axes[1].set(ylabel='New / previous update-node evaluations',title='Fewer evaluations can still cost more')
    axes[1].axhline(1,color='gray',ls='--',lw=1)
    for ax in axes:
        ax.set_xticks(x,['Burger A09','Burger A15','forward-only\nQBot A04','forward-only\nQBot A15'],rotation=10)
        ax.grid(axis='y',alpha=.15)
    fig.suptitle('A1.2 | Certificate inheritance | BLOCKING replay, not real time',fontsize=14)
    fig.text(.5,.02,'Same snapshots, grid and accuracy; new upward-rounded arithmetic. Two workers per sparse run.\n'
             'Solver timings include inheritance checks; exclude JIT, reference I/O, independent audits and startup conversion.\n'
             'Node counts exclude checking/queue work; wall times are single-run measurements, not statistical speedup estimates.',ha='center',fontsize=9)
    fig.tight_layout(rect=(0,.13,1,.95));fig.savefig(out/'cost_comparison.png',dpi=160);plt.close(fig)
    write_json(out/'comparison.json',dict(all_passed=True,cases=summaries,
        acceptance_sha256=sha(out/'acceptance.json'),figure_sha256=sha(out/'cost_comparison.png')))
    for r in summaries:print(json.dumps(r),flush=True)


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--out',type=Path,default=OUT)
    report(ap.parse_args().out)
