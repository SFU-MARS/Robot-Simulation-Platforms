"""Does a primitive help when an obstacle appears at once? Offline, exact geometry, no detection and no closed loop.

Event: one box of a scene is absent, the field of the other walls has converged (T = 40 s), then the box appears.
starts: ell      ell of the new map
        prev     min(ell, W_old)
        outer    min(ell, W_old, V_f), V_f placed on the four sides of the box offset by the footprint, square corners,
                 as the detector would do without any error
        far      outer, but a face says nothing outside the reliable part of its table. There the placement uses a lower
                 bound of V0, which suits a backup filter and not a start field
        inner    as far, min(ell, W_old, phi(V_f)), rectangles inside the offset box (rounded corners). With the terminal
                 l_f = max(|x|, sqrt(alpha)|y|)-L/2 of a rectangle inside {ell <= 0}, ell <= phi(l_f) for
                 phi(s) = s sqrt(1+1/alpha) (s >= 0), s/sqrt(alpha) (s < 0); phi is increasing, so phi(V_f) >= J.
        ideal    min(ell, W_old, J_box), J_box the converged field of the new box alone: the limit of any primitive
        cap      min(ell, W_old, V_c), V_c from the capsule tables of a14_capsule.py on the four real sides of the box
        cap2     the same with tables of half the spacing in x, y and theta
        one, two min(ell, W_old, .) with the converged fields of the single sides, and of the pairs of adjacent sides, solved on
                 the grid of the scene: the limits of any table for one wall and for a corner (--pairs)
        near     as ideal, but for the box together with each other obstacle in turn: pairs of obstacles (--pairs)
        slide<n> n tables (--slide), minimum over all shifts along the side
Reference J: T = 40 s on the new map. States: heading towards the box, nominal straight ahead at constant speed, J > 0.
critical: the margin rule (4 cm, with fallback) on J replaces the nominal control. easy: it keeps it.
"""
from argparse import ArgumentParser
from contextlib import ExitStack
import ctypes as ct
import json
from math import ceil
from pathlib import Path

import numpy as np

from benchmarks.a13_timing import obs
from benchmarks.a14_capsule import Capsules, edges
from benchmarks.a14_cases import Primitive, scene_inputs
from benchmarks.a14_feedback import Resident
from benchmarks.a14_starts import pick
from benchmarks.a14_sweep import controller, prepare, write_json
from nav_core.safety.scene import place_faces

BUDGETS = (0, 4, 8, 16, 24, 32, 48, 64, 96, 128, 192, 256, 370)
STARTS = ('ell', 'prev', 'outer', 'far', 'inner', 'ideal', 'cap', 'cap2')


def sides(box, r, L, l_min, inner):
    """Segments (a, b, normal) in model units. inner: chords of the rounded offset box, at least l_min long."""
    h, c, s = np.asarray(box.half)+0., np.cos(box.yaw), np.sin(box.yaw)
    R, out = np.array([[c, -s], [s, c]]), []
    for axis in (0, 1):
        n, t = np.eye(2)[axis], np.eye(2)[1-axis]
        chords = [(h[axis]+r, h[1-axis]+r)]                 # distance of the side, half length
        if inner:
            chords = []
            for a in (0., np.pi/6, np.pi/3):
                half = max(h[1-axis]+r*np.sin(a), l_min*L/2)
                if half <= h[1-axis]+r:
                    d = h[axis]+np.sqrt(r*r-(half-h[1-axis])**2)
                    if not any(abs(d-e) < 1e-9 for e, _ in chords):
                        chords.append((d, half))
        for d, half in chords:
            for sign in (-1, 1):
                p = np.asarray(box.center)+R@(sign*d*n)
                out.append(((p-R@(half*t))/L, (p+R@(half*t))/L, R@(sign*n)))
    return out


def main():
    ap = ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--lib', type=Path, required=True, help='built from a14_starts.cu')
    ap.add_argument('--scenes', type=Path, required=True)
    ap.add_argument('--states', type=int, default=300)
    ap.add_argument('--refine', type=int, nargs=3, default=(1, 1, 1), metavar=('XY', 'THETA', 'V'))
    ap.add_argument('--budgets', type=int, nargs='+', default=BUDGETS)
    ap.add_argument('--halves', type=float, nargs='+', help='tabulated half lengths of the capsules in metres')
    ap.add_argument('--slide', nargs='+', default=[], help='sets of half lengths, for example 0 0,.1,.4')
    ap.add_argument('--pairs', action='store_true')
    ap.add_argument('--only', nargs='+', help='starts to score')
    ap.add_argument('--truth', action='store_true', help='also score the choices on a finer grid (xy/3, theta/2, T = 15 s)')
    ap.add_argument('--cases', nargs='+', required=True)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    cases = {c['id']: c for c in json.loads(args.scenes.read_text())['cases']}
    for name in args.cases:
        case = cases[name]
        g, op, p, v0, _ = scene_inputs(case, tuple(args.refine))
        L, r, e = p.units.length, p.footprint_radius, .04/p.units.length
        boxes = obs.scene(case)['w'].boxes
        S, G = np.array(case['start'][:2]), np.array(case['goal'])
        line = S+np.linspace(.1, .9, 60)[:, None]*(G-S)
        new = int(np.argmin([b.distance(line).min() for b in boxes[:len(case['boxes'])]]))
        xy = np.stack(np.meshgrid(*g.axes()[:2], indexing='ij'), -1).reshape(-1, 2)*L
        sdf = lambda bs, x: (np.min([b.distance(x) for b in bs], 0)-r)/L
        rest = [b for i, b in enumerate(boxes) if i != new]
        plane = {k: sdf(b, xy).reshape(op.shape[:2]).astype(np.float32) for k, b in
                 (('old', rest), ('box', [boxes[new]]), ('new', boxes))}
        full = ceil(40/(op.dt*p.units.time))
        rng = np.random.default_rng(int(case['scenario_seed'] if 'scenario_seed' in case else 7)+1)
        with ExitStack() as stack, controller(p) as gate:
            d = Resident(args.lib, op, 32)
            stack.callback(d.close)
            d.dll.write_field.restype = ct.c_char_p
            prim = Primitive(args.lib, g, v0)
            stack.callback(prim.close)
            J, low_size, place_ms = {}, {}, {}
            for k, a in plane.items():
                d.seed(a)
                d.run(full, 3)
                J[k] = d.field()
            ell = np.broadcast_to(plane['new'][:, :, None, None], op.shape)
            V = {}
            faces = {}
            for k in ('outer', 'far', 'inner'):
                seg = sides(boxes[new], r, L, v0.l_min, k == 'inner')
                faces[k] = len(seg)
                for one in ([seg] if k == 'outer' else [[t] for t in seg]):
                    f = place_faces(v0, one, gate.placement, None)
                    d.seed(np.full(op.shape[:2], 1e3, np.float32))
                    prim.place(d, f)
                    v = d.field()
                    if k != 'outer':
                        c, s, w = np.cos(f.beta[0]), np.sin(f.beta[0]), xy/L-f.center[0]
                        far = (np.maximum(np.abs(c*w[:, 0]+s*w[:, 1])-f.collapse[0], 0) > v0.reliable[0]) | \
                              (np.abs(c*w[:, 1]-s*w[:, 0]) > v0.reliable[1])
                        v[far.reshape(op.shape[:2])] = 1e3
                    V[k] = np.minimum(V.get(k, 1e3), v)
            sa = np.sqrt(v0.alpha)
            V['inner'] = np.where(V['inner'] > 0, V['inner']*np.sqrt(1+1/v0.alpha), V['inner']/sa).astype(np.float32)
            V['ideal'] = J['box']
            for k, fine in (('cap', 1), ('cap2', 2))[:1 if args.refine[0] > 1 else 2]:
                caps = Capsules(args.lib, g, op, p, v0.dynamics_params, fine, 30*fine, args.halves)
                stack.callback(caps.close)
                V[k] = caps.field(d, edges(boxes[new]))
                caps.field(d, edges(boxes[new]))
                low_size[k], place_ms[k] = caps.bytes/1e6, caps.place_ms
            for text in args.slide:
                halves = [float(v) for v in text.split(',')]
                k = f'slide{len(halves)}'
                caps = Capsules(args.lib, g, op, p, v0.dynamics_params, 1, 30, halves, slide=True)
                stack.callback(caps.close)
                caps.field(d, edges(boxes[new]))
                V[k] = caps.field(d, edges(boxes[new]))
                low_size[k], place_ms[k] = caps.bytes/1e6, caps.place_ms
            if args.pairs:
                def sides_of(which):
                    out = np.full(len(xy), np.inf)
                    for a, b in (edges(boxes[new])[i % 4] for i in which):
                        t = np.clip((xy-a)@(b-a)/((b-a)@(b-a)), 0, 1)
                        out = np.minimum(out, np.linalg.norm(xy-a-t[:, None]*(b-a), axis=1))
                    return (out-r)/L
                sets = {'one': [sides_of([i]) for i in range(4)], 'two': [sides_of([i, i+1]) for i in range(4)],
                        'near': [sdf([boxes[new], b], xy) for b in rest]}
                for k, planes in sets.items():
                    for a in planes:
                        d.seed(a.reshape(op.shape[:2]).astype(np.float32))
                        d.run(full, 3)
                        v = d.field()
                        V[k] = np.minimum(V[k], v) if k in V else v
            base = np.minimum(ell, J['old'])
            B = {'ell': ell, 'prev': base, **{k: np.minimum(base, v) for k, v in V.items()}}
            B = {k: v for k, v in B.items() if not args.only or k in args.only}
            inside = np.s_[1:-1, 1:-1]
            low = {k: [float(np.mean(b[inside] < J['new'][inside]-.01)), float((J['new']-b)[inside].max()*L)] for k, b in B.items()}

            # states driving at the new box
            if args.truth:
                gf, of, *_ = scene_inputs(case, (3*args.refine[0], 2, 1))
                xf = np.stack(np.meshgrid(*gf.axes()[:2], indexing='ij'), -1).reshape(-1, 2)*L
                df = Resident(args.lib, of, 32)
                df.seed(sdf(boxes, xf).reshape(of.shape[:2]).astype(np.float32))
                df.run(ceil(15/(of.dt*p.units.time)), 3)
                fine_J = df.field().reshape(-1)
                df.close()
            queries, info = [], []
            reach = .5 if len(op.shape) and op.shape[2] == 1 else 1.4
            for _ in range(200*args.states):
                if len(queries) == args.states:
                    break
                aim = boxes[new].center+rng.uniform(-1, 1)*np.array([np.cos(boxes[new].yaw), np.sin(boxes[new].yaw)])*boxes[new].half[0]
                psi, dist = rng.uniform(-np.pi, np.pi), rng.uniform(r, r+reach)
                pos = aim-dist*np.array([np.cos(psi), np.sin(psi)])
                if sdf(boxes, pos[None])[0] <= 0:
                    continue
                x = [*pos, psi+rng.uniform(-.3, .3)]
                nominal = [0.]
                if op.shape[2] > 1:
                    x.append(rng.uniform(p.model.v_min, p.model.v_max))
                    nominal = [0., 0.]
                try:
                    q = prepare(gate, g, dict(state=x, nominal=nominal))
                except ValueError:
                    continue
                h, ho = (q['w']@J[k].reshape(-1)[q['indices']].astype(float) for k in ('new', 'old'))
                if h[0] <= 0 or h[1:].max() <= 0 or pick(ho, e) != 0:        # avoidable, and no reason to act before
                    continue
                t = None
                if args.truth:
                    qf = prepare(gate, gf, dict(state=x, nominal=nominal))
                    np.testing.assert_array_equal(qf['actions'], q['actions'])
                    t = qf['w']@fine_J[qf['indices']].astype(float)
                queries.append((q, h, pick(h, e), t))
                info.append([*x, float(sdf([boxes[new]], pos[None])[0]*L)])
            out = {}
            for k, b in B.items():
                b = np.array(b, np.float32)
                b[[0, -1]], b[:, [0, -1]] = ell[[0, -1]], ell[:, [0, -1]]
                d.seed(plane['new'])
                Primitive.check(d.dll.write_field(d.s, np.ascontiguousarray(b.transpose(2, 3, 0, 1)).ctypes))
                done = 0
                for n in args.budgets:
                    if n > done:
                        d.run(n-done, 3)
                    done, f = n, d.field().reshape(-1)
                    if n == 0:
                        np.testing.assert_array_equal(f, b.reshape(-1))
                    z = dict(critical=0, easy=0, kept=0, fails=0, unsafe=0, blocked=0, extra=0, true_need=0, true_fails=0, true_unsafe=0)
                    for q, h, ref, t in queries:
                        a = pick(q['w']@f[q['indices']].astype(float), e)
                        z['blocked'] += a < 0
                        if t is not None and t[0] > 0 and t[1:].max() > 0 and pick(t, e) != 0:
                            z['true_need'] += 1
                            if a >= 0:
                                ok = (t[1:]-e >= .8*(t[0]-e)).any()
                                z['true_fails'] += bool(t[1+a]-e < .8*(t[0]-e) if ok else t[1+a] < t[1:].max()-.01)
                                z['true_unsafe'] += bool(t[1+a] <= 0)
                        if ref == 0:
                            z['easy'] += 1
                            z['extra'] += a > 0
                        else:
                            z['critical'] += 1
                            z['kept'] += a == 0
                            ok = (h[1:]-e >= .8*(h[0]-e)).any()
                            z['fails'] += bool(a >= 0 and (h[1+a]-e < .8*(h[0]-e) if ok else h[1+a] < h[1:].max()-.01))
                            z['unsafe'] += bool(a >= 0 and h[1+a] <= 0)
                    out[f'{k}_{n}'] = z
        write_json(args.out/f'{name}.json', dict(case=name, box=new, faces=faces, table_mb=low_size, place_ms=place_ms, l_min=v0.l_min*L, below_J=low, arms=out, states=info))
        print(name, 'box', new, 'states', len(queries), 'critical', out[f'{next(iter(B))}_0']['critical'], {k: round(v) for k, v in low_size.items()}, 'MB', 'share below J / max cm',
              {k: (round(v[0], 3), round(100*v[1], 1)) for k, v in low.items()}, flush=True)
        for n in args.budgets[::3]:
            print('   ', n, {k: tuple(out[f'{k}_{n}'][m] for m in ('kept', 'fails', 'unsafe', 'blocked', 'extra')) for k in B}, flush=True)


if __name__ == '__main__':
    main()
