"""Actual ODP V0 -> anchor-aligned continuation, with single/pair diagnostics.

Direct fields are evaluators ONLY. All method initializers use the existing NPZ.
Run from nav_core with PYTHONPATH=.:../fast-brt. No online defaults change.
"""
import argparse
import json
import math
from pathlib import Path
import time

import numpy as np

from benchmarks.a_theory_validation import write_json, sha, digest_array
from benchmarks.a_primitive_validation import metrics
from nav_core.robots import load_profile, ROBOTS_DIR
from fast_brt.query import PrimitiveV0
from fast_brt.aligned import PrimitiveFrame, PrimitiveAlignedPatch, sample_axes
from fast_brt.primitive_audit import finite_reference, _reference

OUT = Path('benchmarks/results/experiment_a/primitive_aligned')


def make_faces(v0, frame, configs):
    a, b, normals = [], [], []
    for center, angle, length in configs:
        beta = math.radians(angle)
        tangent = np.array([np.cos(beta), np.sin(beta)])
        normal = np.array([-tangent[1], tangent[0]])
        middle = np.asarray(center) + length/(2*np.sqrt(v0.alpha))*normal
        a.append((middle-length/2*tangent) @ frame.rotation.T + frame.center)
        b.append((middle+length/2*tangent) @ frame.rotation.T + frame.center)
        normals.append(normal @ frame.rotation.T)
    return v0.place(a, b, normals)


def summarize(U, J, ell, mask):
    return dict(**metrics(U[mask], J[mask]),
        max_lower_gap=float(np.maximum(J-U, 0)[mask].max()),
        lower_count_1e6=int(((J-U)[mask] > 1e-6).sum()),
        max_upper_gap=float(np.maximum(U-ell, 0)[mask].max()))


def evaluate(robot, v0, profile, name, configs, half, source, boundary='primitive'):
    start = time.perf_counter()
    desired = PrimitiveFrame((1.234, -.789), math.radians(37))
    faces = make_faces(v0, desired, configs)
    frame = PrimitiveFrame(tuple(faces.center[0]), float(faces.beta[0]))
    slices = []
    for d in [0, 1]:
        center = int(round(-v0.lo[d]/v0.dx[d])); radius = int(round(half/v0.dx[d]))
        slices.append(slice(center-radius, center+radius+1))
    patch = PrimitiveAlignedPatch(v0, frame, slices)
    Ucap, ell, raw, transfers = patch.initialize(faces)
    if boundary == 'primitive':
        ell = patch.boundary(ell, Ucap)
    U = patch.boundary(Ucap, ell)
    op = patch.operator; shape = patch.shape4
    term = ell.reshape(shape)
    interior = np.ones(shape, bool); interior[[0, -1]] = False; interior[:, [0, -1]] = False
    roi2 = (abs(patch.axes[0])[:, None] <= .6+1e-9) & (abs(patch.axes[1])[None, :] <= .6+1e-9)
    roi = np.broadcast_to(roi2[:, :, None, None], shape) & interior
    print('START', robot, name, patch.shape, flush=True)

    # Finite-time reference, computed from terminal ONLY for measurement.
    D, ds = finite_reference(term, op, v0.horizon)
    print('  finite evaluator done', flush=True)
    # Cold fixed-point evaluator and independent lower bracket use the SAME b.
    J, js = op.solve(term, term, mode='full_f', tol=1e-8, budget=6000)
    print('  upper reference', js['sweeps'], js['residual_F'], flush=True)
    low = patch.boundary(np.full(patch.shape, ell.min()), ell).reshape(shape)
    lower, ls = op.solve(low, term, mode='full_f', tol=1e-8, budget=6000)
    print('  lower reference', ls['sweeps'], ls['residual_F'], flush=True)
    # Method: descending full patch update from actual exported V0 union.
    W, ws = op.solve(U.reshape(shape), term, mode='full_g', tol=1e-8, budget=6000)
    assert js['converged'] and ls['converged'] and ws['converged'], (js, ls, ws)

    # Continuation parity, including independently vectorized PDE evaluation.
    N = 8
    continued = patch.advance(U, ell, N)
    independent = U.reshape(shape).copy()
    for _ in range(N): independent = op.step_numpy(independent, term)
    vectorized_error = float(abs(continued.reshape(shape)-independent).max())
    # Transform WORLD dynamics back to anchor basis, independently rebuild cx/cy.
    th = op.theta + frame.beta
    world_rate = op.speeds[:, None, None] * np.stack((np.cos(th), np.sin(th)), axis=-1)[None]
    local_rate = world_rate @ frame.rotation
    cx = op.dt*local_rate[..., 0]/op.dx; cy = op.dt*local_rate[..., 1]/op.dy
    rotated = _reference(U.ravel().copy(), ell.ravel(), shape, cx, cy, op.bt, op.bv, N).reshape(shape)
    rotated_error = float(abs(rotated-continued.reshape(shape)).max())

    rng = np.random.default_rng(20261223)
    ids = rng.choice(raw.size, min(2048, raw.size), replace=False)
    ii = np.unravel_index(ids, patch.shape)
    q = np.column_stack([axis[i] for axis, i in zip(patch.axes, ii)])
    world = frame.to_world(q)
    aligned_error = float(abs(patch.query(raw, world)-raw.ravel()[ids]).max())
    existing_query = v0.min_value(world, faces)
    query_error = float(abs(existing_query-raw.ravel()[ids]).max())
    # Global rigid transformation of the entire scene leaves relative queries unchanged.
    zero = PrimitiveAlignedPatch(v0, PrimitiveFrame((0., 0.), 0.), slices)
    _, ell_zero, raw_zero, _ = zero.initialize(frame.faces_to_local(faces))
    rigid_error = float(abs(raw_zero-raw).max())
    # Gradient chain rule and independent finite-difference check, away from knots.
    qi = q[:64].copy()
    qi[:, :2] = np.clip(qi[:, :2]+.27*v0.dx[:2], -.537, .537)
    qi[:, -1] += .31*v0.dx[-1]
    if v0.dims == 4: qi[:, 2] = .431
    wi = frame.to_world(qi)
    val, gradient = patch.query(U, wi, gradient=True)
    grad_error = 0.
    for d in range(v0.dims):
        plus, minus = wi.copy(), wi.copy(); plus[:, d] += 1e-7; minus[:, d] -= 1e-7
        fd = (patch.query(U, plus)-patch.query(U, minus))/(2e-7)
        grad_error = max(grad_error, float(abs(fd-gradient[:, d]).max()))
    assert max(vectorized_error, rotated_error, aligned_error, query_error, rigid_error) < 2e-11
    assert grad_error < 1e-6

    result = dict(robot=robot, name=name, date='2026-12-23', source=source,
        geometry=[dict(center=list(c), angle_degrees=a, length=L) for c, a, L in configs],
        contract=patch.contract(profile.units.length, profile.units.time), transfers=transfers,
        boundary=boundary, initializer='actual exported NPZ only; length shift/min/terminal cap; common XY boundary imposed',
        hashes=dict(initial=digest_array(U), terminal=digest_array(ell), updated=digest_array(W)),
        raw_terminal_upper_gap=float(np.maximum(raw-ell, 0).max()),
        parity=dict(nodes_sampled=len(ids), stored_node_query=aligned_error, existing_v0_query=query_error,
            global_rigid_query=rigid_error, continuation_steps=N, compiled_vs_numpy=vectorized_error,
            world_dynamics_vs_canonical=rotated_error, gradient_finite_difference=grad_error,
            continuation_change=float(abs(continued-U).max())),
        finite_direct=dict(definition='F^N(ell), same patch geometry/operator/common fixed XY data, export horizon; numerical evaluator, not analytic truth',
            solve=ds, comparison_roi=metrics(raw.reshape(shape)[roi], D[roi]),
            comparison_interior=metrics(raw.reshape(shape)[interior], D[interior])),
        reference=js, lower_reference=ls, update=ws,
        bracket_width_roi=float(abs(J-lower)[roi].max()), bracket_width_interior=float(abs(J-lower)[interior].max()),
        initial_roi=summarize(U.reshape(shape), J, term, roi),
        initial_interior=summarize(U.reshape(shape), J, term, interior),
        updated_roi=summarize(W, J, term, roi),
        lower_bracket_witness_gap=float(np.maximum(lower-U.reshape(shape), 0)[roi].max()),
        seconds=time.perf_counter()-start)
    path = OUT/(robot+'_'+name)
    result['contract']['xy_boundary'] = ('fixed capped actual union values' if boundary == 'primitive' else 'fixed terminal ell')
    write_json(Path(str(path)+'.json'), result)
    # Select the slice containing the largest ROI lower-order witness.
    witness = np.where(roi, J-U.reshape(shape), -np.inf)
    ix, iy, kv, kt = np.unravel_index(np.argmax(witness), shape)
    np.savez_compressed(Path(str(path)+'.npz'), x=patch.axes[0], y=patch.axes[1],
        U=U.reshape(shape)[:, :, kv, kt], raw=raw.reshape(shape)[:, :, kv, kt],
        ell=term[:, :, kv, kt], W=W[:, :, kv, kt], J=J[:, :, kv, kt], D=D[:, :, kv, kt],
        theta=op.theta[kt], speed=op.speeds[kv], witness_xy=[patch.axes[0][ix], patch.axes[1][iy]])
    print('DONE', robot, name, json.dumps(dict(seconds=result['seconds'], finite=result['finite_direct']['comparison_roi']['max_abs'],
        gap=result['initial_roi']['max_lower_gap'], bracket=result['bracket_width_roi'], residual_F=ws['residual_F'])), flush=True)
    return result


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--robots', nargs='+', default=['burger', 'qbot_forward'])
    ap.add_argument('--cases', nargs='*')
    ap.add_argument('--half', type=float, default=1.2)
    ap.add_argument('--suffix', default='')
    ap.add_argument('--boundary', choices=['primitive', 'terminal'], default='primitive')
    ap.add_argument('--overwrite', action='store_true', help='recompute checkpoints after source changes')
    args = ap.parse_args(); OUT.mkdir(parents=True, exist_ok=True)
    code = {str(p): sha(p) for p in [Path(__file__), Path('../fast-brt/fast_brt/aligned.py'),
        Path('../fast-brt/fast_brt/theory_reference.py'), Path('../fast-brt/fast_brt/primitive_audit.py'), Path('../fast-brt/fast_brt/query.py')]}
    configs = {**{'single_L'+str(L): [((0, 0), 0, L)] for L in [.6, 1., 2.]},
        **{name: [((0, 0), 0, 1.), ((.4, .4), angle, 1.)] for name, angle in [('parallel', 0), ('orthogonal', 90), ('oblique37', 37)]}}
    for robot in args.robots:
        profile = load_profile(robot); source_path = ROBOTS_DIR.parent/profile.base_value
        source = dict(asset=str(source_path), sha256=sha(source_path), code=code)
        v0 = PrimitiveV0.load(source_path)
        for name, config in configs.items():
            if args.cases and name not in args.cases: continue
            name += '_'+args.boundary+args.suffix
            path = OUT/(robot+'_'+name+'.json')
            if path.exists() and not args.overwrite:
                saved = json.loads(path.read_text())
                assert saved['source'] == source, 'source changed; use a new suffix or explicitly archive old results'
                expected_xy = [2*int(round(args.half/v0.dx[d]))+1 for d in (0, 1)]
                assert saved['contract']['patch_shape'][:2] == expected_xy, 'patch size changed; use --suffix or --overwrite'
                continue
            evaluate(robot, v0, profile, name, config, args.half, source, args.boundary)


if __name__ == '__main__': main()
