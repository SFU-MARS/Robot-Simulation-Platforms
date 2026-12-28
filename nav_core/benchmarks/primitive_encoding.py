"""Compare native ODP tables and an optional CUDA replication with the arc formula."""
import argparse
import json
from pathlib import Path
import numpy as np

from burger_analytic import primitive
from primitive_odp_native import GUARD, SHAPES, PrimitiveV0, sha


def residual(w, ell, theta):
    # Interior stencil only. No exterior data enter these nodes.
    w, ell = [a.reshape(49, 49, 60) for a in (w, ell)]
    b = w[1:-1, 1:-1]
    vx, vy = np.cos(theta), np.sin(theta)
    x = np.where(vx >= 0, w[2:, 1:-1], w[:-2, 1:-1])
    y = np.where(vy >= 0, w[1:-1, 2:], w[1:-1, :-2])
    t = np.maximum(np.roll(b, 1, 2), np.roll(b, -1, 2))
    dt = .8/(40+60/(2*np.pi))
    step = b + dt*(abs(vx)*(x-b)/.05 + abs(vy)*(y-b)/.05 + (t-b)/(2*np.pi/60))
    diff = np.minimum(ell[1:-1, 1:-1], step) - b
    i, j, k = np.unravel_index(np.argmax(diff), diff.shape)
    return dict(dt=dt, positive=int((diff > 1e-10).sum()), nodes=diff.size,
                max=float(diff.max()), min=float(diff.min()),
                at=[(int(i)-23)*.05, (int(j)-23)*.05, float(theta[k])],
                value=float(b[i, j, k]), proposal=float(b[i, j, k]+diff.max()))


def evaluate(previous, work, out):
    out.mkdir(exist_ok=False)
    with np.load(previous/'audit/bounds.npz') as f:
        z, ell, lo, hi, unsafe, safe = [f[k] for k in ('states','ell','lower','upper','unsafe','safe')]
    exact = primitive(z) - .5
    assert np.all(lo <= exact+1e-10) and np.all(exact <= hi+1e-10)
    outside = ell > GUARD
    neg, pos = outside & (exact < -GUARD), outside & (exact > GUARD)
    assert np.all(neg[unsafe]) and np.all(pos[safe])
    arrays = dict(z=z, exact=exact)
    result = dict(nodes=len(z), outside=int(outside.sum()), negative=int(neg.sum()),
                  positive=int(pos.sum()), guard=GUARD, excluded=int(sum(outside & ~(neg|pos))),
                  residual=residual(exact, ell, z[:60, 2]), rows=[])
    for label, (n, _, m) in dict(SHAPES, fine=(961, 961, 120)).items():
        gpu = label == 'fine'
        step = np.array([12/(n-1), 12/(n-1), 2*np.pi/m])
        origin = [-6, -6, -np.pi]
        idx = np.rint((z-origin)/step).astype(int)
        np.testing.assert_allclose(origin+idx*step, z, rtol=0, atol=1e-13)
        for acc in (['medium'] if gpu else ['low','medium']):
            for enc in ['linear', 'quadratic']:
                quad = enc == 'quadratic'
                if gpu:
                    path = work/(enc+'_gpu.npy')
                    data = np.load(path, mmap_mode='r')
                else:
                    path = (work/f'quadratic_{acc}_{n}_{m}.npz' if quad
                            else previous/'initial'/f'{acc}_{label}.npz')
                    table = PrimitiveV0.load(path)
                    assert table.encoding == enc and table.meta['accuracy'] == acc
                    assert table.alpha == 20. and table.horizon == 2.
                    assert table.dynamics_params == dict(v=1, wMax=1, uMode='max')
                    assert table.meta['target_set_mode'] == 'brt' and table.meta['solver'] == 'odp'
                    np.testing.assert_allclose(table.lo+table.dx*idx, z, rtol=0, atol=1e-13)
                    data = table.data
                assert data.shape == (n,n,m) and data.dtype == np.float32 and np.isfinite(data).all()
                raw = data[tuple(idx.T)].astype(float)
                converted = np.sqrt(np.maximum(raw,0)) if quad else raw
                v = converted-.5
                arrays[f'{acc}_{label}_{enc}'] = v
                k=(n-1)//2
                y = (np.arange(n)-k)*step[1]
                mask=(y>=.5)&(y<=1.2+1e-12)
                line=data[k,mask,m//4].astype(float)-(.25 if quad else .5)
                assert line[0]<0<line[-1] and np.count_nonzero(np.diff(line>0))==1
                j=np.flatnonzero(line>0)[0]
                zero=np.interp(0.,line[j-1:j+1],y[mask][j-1:j+1])
                probe=v.reshape(49,49,60)[24,42,15]
                row=dict(grid=[n,n,m], backend='cuda-port' if gpu else 'odp', accuracy=acc,
                         encoding=enc, sha256=sha(path), raw_negative=int(sum(raw<0)),
                         probe=float(probe), zero=float(zero), mae=float(abs(v-exact).mean()),
                         max_abs=float(abs(v-exact).max()), false_safe=int(sum(neg & (v>GUARD))),
                         false_unsafe=int(sum(pos & (v < -GUARD))), near_zero=int(sum(outside & (abs(v)<=GUARD))),
                         prior_false_safe=int(sum(unsafe & (v>GUARD))), prior_false_unsafe=int(sum(safe & (v < -GUARD))))
                print(n,m,acc,enc,*[round(row[k],7) for k in ('probe','zero','mae','false_safe','false_unsafe','near_zero','raw_negative')])
                result['rows'].append(row)
    print({k:x for k,x in result.items() if k!='rows'})
    (out/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    np.savez_compressed(out/'samples.npz', **arrays)


if __name__ == '__main__':
    p=argparse.ArgumentParser()
    for name in ['previous','work','out']:
        p.add_argument('--'+name, type=Path, required=True)
    evaluate(**vars(p.parse_args()))
