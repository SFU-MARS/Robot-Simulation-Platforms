"""Warm initializer projection; reference is opened only after certification."""
import argparse,json,time
from pathlib import Path
import numpy as np
from fast_brt.theory_reference import MonotoneReference
from fast_brt.initializer_certificate import UpwardInitializer
from benchmarks.primitive_initializer_bound import measure
from benchmarks.a_theory_validation import write_json,sha,digest_array

OUT=Path('benchmarks/results/experiment_a/primitive_initializer_bound')


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--robots',nargs='+',default=['burger','qbot_forward'])
    args=ap.parse_args()
    for robot in args.robots:
        original=OUT/(robot+'_oblique37.json');contract=json.loads(original.read_text())
        full=OUT/(robot+'_oblique37_full.npz');grid=contract['grid'];axes=grid['axes']
        # NPZ is lazy: only the actual cached initializer and terminal are read.
        with np.load(full) as z:U=z['U'];ell=z['terminal']
        assert digest_array(U.reshape(grid['patch_shape']))==contract['initial_sha256']
        op=MonotoneReference(U.shape,grid['source_spacing'][0],grid['source_spacing'][1],
            np.array(axes[-1]),np.array(axes[2]) if U.shape[2]>1 else np.ones(1),
            w_max=grid['dynamics']['wMax'],a_max=grid['dynamics'].get('aMax',0))
        assert op.dt==grid['dt']
        project=UpwardInitializer(U,ell,op);trace=[]
        for budget in [1,8,32,128,256,512,1024,2048]:
            cert=project.advance(budget-project.sweeps)
            trace.append(dict(sweeps=project.sweeps,seconds=project.seconds,**cert))
            print(robot,trace[-1],flush=True)
            if cert['certified']:break
        B=project.value.copy()
        result=dict(robot=robot,date='2026-12-23',method='upward from actual cached union; exact outward supersolution check',
            inputs='U, ell, stored operator and boundary only; no direct or joint reference input',trace=trace,
            source=dict(contract_sha256=sha(original),arrays_sha256=sha(full),
                code={str(p):sha(p) for p in [Path(__file__),Path('../fast-brt/fast_brt/initializer_certificate.py'),
                       Path('../fast-brt/fast_brt/upper_envelope.py'),Path('../fast-brt/fast_brt/theory_reference.py')]}))
        if not cert['certified']:
            write_json(OUT/(robot+'_upward_certificate.json'),result)
            raise RuntimeError('Budget ended without certificate; intermediate field is NOT certified')
        # Evaluation starts here, only after reference-free certification.
        with np.load(full) as z:J=z['J'];lower=z['lower']
        mask=np.ones(U.shape,bool);mask[[0,-1]]=False;mask[:,[0,-1]]=False
        lift=(B-U)[mask]
        result.update(max_correction=float(lift.max()),mean_correction=float(lift.mean()),
            unchanged_fraction_1e6=float(np.mean(lift<=1e-6)),exact_unchanged_fraction=float(np.mean(lift==0)),
            vs_reference=measure(B,J,mask),below_reference_lower_max=float(np.maximum(lower-B,0)[mask].max()))
        W,solve=op.solve(B,ell,mode='full_g',tol=1e-11,budget=12000)
        result['joint_update']=dict(solve=solve,error=measure(W,J,mask))
        assert solve['converged'] and result['joint_update']['error']['max_abs']<2e-8
        assert result['below_reference_lower_max']<1e-12
        write_json(OUT/(robot+'_upward_certificate.json'),result)
        ix,iy,iv,it=contract['witness']['index']
        np.savez_compressed(OUT/(robot+'_upward_certificate.npz'),x=axes[0],y=axes[1],
            U=U[:,:,iv,it],B=B[:,:,iv,it],updated=W[:,:,iv,it],J=J[:,:,iv,it])
        print('DONE',robot,result,flush=True)


if __name__=='__main__':main()
