"""Package frozen A01/A09 ODP jobs and compare returned finite-horizon fields."""
import argparse
import json
from pathlib import Path
import shutil
import tarfile

import numpy as np

from benchmarks.a_scenarios import load_profile, scene
from benchmarks.a_theory_validation import sha, write_json
from fast_brt.odp_reference import grid_spec, terminal

ROOT = Path(__file__).resolve().parents[2]
BASE = ROOT / 'nav_core/benchmarks/results/experiment_a/a1_detection_free'
CONTROLS = BASE.parent / 'a1_coverage_controls'


def make_manifest():
    jobs = []
    for level, xy, theta, accuracy in [('coarse_low',1,1,'low'),('coarse_medium',1,1,'medium'),
                                      ('theta_medium',1,2,'medium'),('fine_medium',2,2,'medium')]:
        jobs.append(dict(id='physical__'+level+'__T4',stage='pilot',geometry='physical',level=level,
                         xy_factor=xy,theta_factor=theta,accuracy=accuracy,horizon_s=4.,padding_m=.85))
    for horizon in [2.,8.]:
        jobs.append(dict(id='physical__fine_medium__T'+str(int(horizon)),stage='horizon',geometry='physical',level='fine_medium',
                         xy_factor=2,theta_factor=2,accuracy='medium',horizon_s=horizon,padding_m=.85))
    jobs.append(dict(id='physical__fine_medium_wide__T4',stage='boundary',geometry='physical',level='fine_medium_wide',
                     xy_factor=2,theta_factor=2,accuracy='medium',horizon_s=4.,padding_m=1.05))
    jobs.append(dict(id='detected_linear__fine_medium__T4',stage='geometry',geometry='detected_linear',level='fine_medium',
                     xy_factor=2,theta_factor=2,accuracy='medium',horizon_s=4.,padding_m=.85))
    cases=[]
    for name in ['burger_A01','burger_A09']:
        source=BASE/(name+'.json');audit=CONTROLS/(name+'.json')
        r=json.loads(source.read_text());w=json.loads(audit.read_text());p=load_profile('burger')
        with np.load(source.with_suffix('.npz')) as z:
            g=r['grid'];case=dict(id=name,robot='burger',length_unit_m=p.units.length,time_unit_s=p.units.time,
                robot_radius_m=p.footprint_radius,alpha=20.,dynamics_model=dict(v=p.phys['v']*p.units.time/p.units.length,wMax=p.phys['w_max']*p.units.time,uMode='max',disturbance=0.),
                initial_state_physical=r['case']['start'],initial_theta_index=int(z['start_indices'][1]),
                physical_boxes_m=[dict(center=list(b.center),half=list(b.half),yaw=b.yaw) for b in scene(r['case'])['w'].boxes],
                detected_rectangles_model=r['rectangles'],
                base_grid=dict(lo_model=[float(z['x'][0]),float(z['y'][0]),float(z['theta'][0])],
                               shape=[len(z['x']),len(z['y']),len(z['theta'])],spacing_model=g['dx'][0]),
                safe_witnesses=[q for q in w['circles']['states'] if q['safe_periodic_witness']],
                source_sha256={str(source.relative_to(ROOT)):sha(source),str(audit.relative_to(ROOT)):sha(audit)})
            # Confirm independently packaged geometry and units reproduce the
            # archived target before asking mars-14 to solve anything.
            axes=[z['x'],z['y'],z['theta']]
            np.testing.assert_allclose(terminal(case,axes,'physical')[:,:,0],z['physical_clearance'],atol=2e-6,rtol=1e-7)
            np.testing.assert_allclose(terminal(case,axes,'detected_linear')[:,:,0],z['ell_start'],atol=2e-6,rtol=1e-7)
        cases.append(case)
    return dict(format='a1_odp_reference_v1',date='2026-12-24',cases=cases,jobs=jobs,
                target='BRT minVWithV0; max safety control; no disturbance',
                terminal='physical: (min oriented-box signed distance - robot radius) / length unit, includes room walls; detected_linear is a separate control',
                boundary='Native installed ODP derivative boundary, periodic theta; not the previous fixed-Dirichlet stationary reference',
                padding='0.85 m beyond archived A1 domain = v*Tmax + 0.05 m, plus an independent 1.05 m padding control; this is not a discrete boundary-error proof',
                comparison='All jobs are finite-horizon; no direct error/pass test against stationary M5. Check scheme/grid/horizon/domain sensitivity and safe witnesses before adopting any reference.')


def bundle(folder):
    folder=folder.resolve()
    if folder.exists() and any(folder.iterdir()):raise FileExistsError('Use a fresh bundle directory: '+str(folder))
    folder.mkdir(parents=True,exist_ok=True)
    write_json(folder/'manifest.json',make_manifest())
    shutil.copyfile(ROOT/'fast-brt/fast_brt/odp_reference.py',folder/'run_odp_reference.py')
    shutil.copyfile(ROOT/'fast-brt/HJ_local_update/dynamics/dubins_3d.py',folder/'dubins_3d.py')
    script='''#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
sha256sum -c BUNDLE_SHA256SUMS
export OMP_NUM_THREADS="${OMP_NUM_THREADS:-4}"
export OPENBLAS_NUM_THREADS=1
python run_odp_reference.py --preflight
python run_odp_reference.py --stage "${1:-all}"
(cd results && sha256sum -c SHA256SUMS)
tar -czf a1-odp-results.tar.gz manifest.json results
sha256sum a1-odp-results.tar.gz > a1-odp-results.tar.gz.sha256
'''
    (folder/'compute.sh').write_text(script)
    names=['manifest.json','run_odp_reference.py','dubins_3d.py','compute.sh']
    (folder/'BUNDLE_SHA256SUMS').write_text(''.join(sha(folder/n)+'  '+n+'\n' for n in names))
    archive=folder/'a1-odp-job.tar.gz'
    with tarfile.open(archive,'w:gz') as tar:
        for name in names+['BUNDLE_SHA256SUMS']:tar.add(folder/name,arcname=name)
    (folder/'a1-odp-job.tar.gz.sha256').write_text(sha(archive)+'  '+archive.name+'\n')
    print('Prepared',archive,'(16 sequential jobs; pilot stage = 8 jobs)')
    return archive


def compare(manifest_path,results,out):
    """No overwrite of the current A1 gallery or historical numerical fields."""
    manifest=json.loads(manifest_path.read_text());out.mkdir(parents=True,exist_ok=True)
    report=dict(manifest_sha256=sha(manifest_path),completed=[],pending=[],accuracy_certified=False,
                scope='Independent finite-horizon ODP controls; no equality test against stationary cached max/min fields.',pairs={})
    loaded={}
    for case in manifest['cases']:
        fields={}
        for job in manifest['jobs']:
            name=case['id']+'__'+job['id'];path=results/(name+'.json');npz=path.with_suffix('.npz')
            if not path.exists() or not npz.exists():report['pending'].append(name);continue
            r=json.loads(path.read_text())
            if r['contract']['manifest_sha256']!=sha(manifest_path) or r['contract']['job']!=job or r['npz_sha256']!=sha(npz):
                raise ValueError('Output contract/checksum mismatch: '+name)
            with np.load(npz) as z:a={k:z[k] for k in z.files}
            expected=[(n-1)*job['xy_factor']+1 for n in case['base_grid']['shape'][:2]]+[case['base_grid']['shape'][2]*job['theta_factor']]
            if a['value'].shape!=tuple(expected) or not np.isfinite(a['value']).all():raise ValueError('Invalid exported field: '+name)
            expected_axes=[case['base_grid']['lo_model'][k]+np.arange(expected[k])*case['base_grid']['spacing_model']/job['xy_factor'] for k in range(2)]
            expected_axes.append(case['base_grid']['lo_model'][2]+np.arange(expected[2])*2*np.pi/expected[2])
            for key,axis in zip(['x_model','y_model','theta'],expected_axes):np.testing.assert_allclose(a[key],axis,atol=1e-12,rtol=0)
            for wi, witness in enumerate(case['safe_witnesses']):
                ix, iy = np.array(witness['index'], dtype=int)*job['xy_factor']
                theta_index = case['initial_theta_index']*job['theta_factor']
                np.testing.assert_allclose(a['theta'][theta_index], witness['theta_rad'], atol=1e-12, rtol=0)
                np.testing.assert_allclose(a['value'][ix, iy, theta_index], a['witness_values'][wi], atol=0, rtol=0)
            fields[job['id']]=(job,r,a);report['completed'].append(dict(id=name,physical_false_unsafe=r['physical_false_unsafe_count'],elapsed_s=r['elapsed_s'], npz_sha256=r['npz_sha256']))
            report.setdefault('environment', r['contract']['environment'])
        loaded[case['id']]=fields
        # Compare matching physical geometries/horizons, or explicitly labeled
        # horizon/domain controls. Nested nodes avoid interpolation artifacts.
        comparisons=[('scheme','physical__coarse_low__T4','physical__coarse_medium__T4'),
                     ('theta','physical__coarse_medium__T4','physical__theta_medium__T4'),
                     ('xy','physical__theta_medium__T4','physical__fine_medium__T4'),
                     ('horizon_2_4','physical__fine_medium__T2','physical__fine_medium__T4'),
                     ('horizon_4_8','physical__fine_medium__T4','physical__fine_medium__T8'),
                     ('domain','physical__fine_medium__T4','physical__fine_medium_wide__T4')]
        for label,ka,kb in comparisons:
            if ka not in fields or kb not in fields:continue
            ja,_,a=fields[ka];jb,_,b=fields[kb]
            fa,fb=jb['xy_factor']//ja['xy_factor'],jb['theta_factor']//ja['theta_factor']
            bv=b['value'][::fa,::fa,::fb];av=a['value']
            report['pairs'][case['id']+'__'+label]=dict(max_abs=float(np.max(abs(av-bv))),sign_disagreement=int(np.sum((av<0)!=(bv<0))),samples=av.size,
                meaning='Sensitivity, not error to analytic ground truth')
        report.setdefault('witnesses', {})[case['id']] = [
            dict(index=i, state=w, values={key: float(field[2]['witness_values'][i])
                                         for key, field in fields.items()})
            for i, w in enumerate(case['safe_witnesses'])]
    from benchmarks.plot_a1_odp import plot_results
    plot_results(manifest, loaded, out)
    write_json(out/'summary.json',report)
    print('Compared',len(report['completed']),'jobs;',len(report['pending']),'pending. No accuracy certificate inferred.')
    return report


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    op=ap.add_mutually_exclusive_group(required=True)
    op.add_argument('--bundle',type=Path,help='Fresh local directory for manifest and self-contained job tarball')
    op.add_argument('--compare',type=Path,help='Extracted results directory from mars-14')
    ap.add_argument('--manifest',type=Path)
    ap.add_argument('--out',type=Path,default=Path('outputs/a1_odp_comparison'))
    args=ap.parse_args()
    if args.bundle:bundle(args.bundle)
    else:
        if args.manifest is None:ap.error('--compare requires the original local --manifest')
        compare(args.manifest,args.compare,args.out)


if __name__=='__main__':main()
