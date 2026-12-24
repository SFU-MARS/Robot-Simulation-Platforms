"""Aggregate complete-domain production A1, preserving residual semantics."""
import json
from pathlib import Path
from benchmarks.a_theory_validation import write_json
ROOT=Path('benchmarks/results/experiment_a/production_boundary')

def main():
    cases=[json.loads(p.read_text()) for p in sorted(ROOT.glob('*_A*.json'))]
    assert len(cases)==32 and len({d['id'] for d in cases})==32
    assert all(d['provenance']==cases[0]['provenance'] for d in cases)
    groups=[]
    for robot,mode in [('burger','legacy'),('qbot_forward','legacy'),('qbot_forward','constrained')]:
        selected=[(d,next(r for r in d['cases'] if r['mode']==mode)) for d in cases if d['robot']==robot]
        assert len(selected)==16
        row=dict(robot=robot,mode=mode,cases=len(selected),
            all_reference_converged=all(d['reference_stats']['converged'] for d,r in selected),
            all_downward_converged=all(s['converged'] for d,r in selected for s in r['stats'].values()),
            cold_full_F_max=max(r['residuals']['cold']['full_F'] for d,r in selected),
            cold_full_F_pass=sum(r['residuals']['cold']['full_F']<=1e-6 for d,r in selected),
            reuse_full_F_min=min(r['residuals']['reuse']['full_F'] for d,r in selected),
            reuse_full_F_max=max(r['residuals']['reuse']['full_F'] for d,r in selected),
            reuse_full_F_pass=sum(r['residuals']['reuse']['full_F']<=1e-6 for d,r in selected),
            cold_vs_reference_max=max(r['cold_vs_reference']['max_abs'] for d,r in selected),
            cold_vs_reference_miss=sum(r['cold_vs_reference']['miss'] for d,r in selected),
            cold_vs_reference_extra=sum(r['cold_vs_reference']['extra'] for d,r in selected),
            initializer_below_cold_cases=sum(r['initializer_ordering']['below_cold_1e4']>0 for d,r in selected),
            cold_seconds=[r['stats']['cold']['seconds'] for d,r in selected],reuse_seconds=[r['stats']['reuse']['seconds'] for d,r in selected])
        for mask in ['interior','roi']:
            row['reuse_vs_cold_'+mask]={k:sum(r['reuse_vs_cold'][mask][k] for d,r in selected) for k in ['samples','miss','extra']}
        groups.append(row)
    write_json(ROOT/'aggregate.json',dict(groups=groups,provenance=cases[0]['provenance'],notes=['Complete-domain active execution, float32 production; rG pass is not rF pass.','Legacy keeps initializer-dependent derivative bounds; its baseline is same-mode, not strictly same-operator.','No detection or local-window truncation; sign counts are state samples, not collisions.']))
    for row in groups:print(json.dumps({k:v for k,v in row.items() if not k.endswith('_seconds')}))
if __name__=='__main__':main()
