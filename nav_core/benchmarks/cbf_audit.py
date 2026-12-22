"""Development-only CBF diagnostics at fixed logged states, outside timed control."""
import numpy as np

from nav_core.safety.cbf_filter import cbf_controls
from nav_core.safety.witness import arc_step


def classify(h, best):
    if h < 0:
        return 'already_negative'
    return 'rate_only' if best >= 0 else 'negative_next'


def dense_best(g, scene, z, nominal):
    """Superset of the original candidates. No change to the executed action."""
    hi = g.plant_model.u_high if g.four else [1.]
    def axis(i, n, subdivisions):
        a = np.linspace(-hi[i], hi[i], n)
        b = np.linspace(-hi[i], hi[i], (n - 1) * subdivisions + 1)
        return np.unique(np.r_[a, b, nominal[i]])
    w = axis(-1, g.n_w, 8 if g.four else 25)
    if g.four:
        a = axis(0, g.n_a, 8)
        us = np.array(np.meshgrid(a, w, indexing='ij')).reshape(2, -1).T
        nxt = g.plant_model.step_batch(np.repeat(z[None], len(us), axis=0), us, g.sub_dt)
    else:
        nxt = np.repeat(z[None], len(w), axis=0)
        arc_step(nxt, w, g.sub_dt)
    return float(scene.hj_margin(nxt).max() - g.margin_model)


class CBFAudit:
    def __init__(self):
        self.previous = None

    def record(self, gate, x, u, count):
        scene, old = gate.model, self.previous
        self.previous = scene
        z, nominal = gate.to_model(x), gate.control_to_model(u)
        scale = 1000 * gate.units.length

        def margin(model):
            return float(model.hj_margin(z[None])[0] - gate.margin_model) if model is not None else np.inf

        def mm(v):
            return float(v * scale) if np.isfinite(v) else None

        now, before = margin(scene), margin(old)
        changed = old is not None and tuple(map(id, scene.corners)) != tuple(map(id, old.corners))
        q = scene._v0_states(z)
        primitive = (scene.primitive_margin(q) if getattr(scene, 'primitive_extension', False)
                     else scene.v0.margin(q, scene.faces))
        base = float(primitive[0] - gate.margin_model)
        events = []

        def failure(k, state, h, best):
            dense = dense_best(gate, scene, state, nominal)
            target = (1 - gate.gamma) * h
            events.append(dict(k=k, kind=classify(h, best), h_mm=mm(h), best_mm=mm(best),
                               dense_mm=mm(dense), target_mm=mm(target), dense_feasible=dense >= target,
                               dense_nonnegative=dense >= 0))

        if count:
            cbf_controls(scene, z, nominal, gate.n_sub, gate.sub_dt, gate.gamma, gate.margin_model,
                         gate.plant_model if gate.four else None, gate.n_w, gate.n_a, relax_rate=gate.relax_rate,
                         window_entry=getattr(gate, 'window_entry', False),
                         penalize_slack=getattr(gate, 'penalize_slack', False),
                         on_failure=failure, maximize_margin=getattr(gate, "guard_active", False))
            if len(events) != count:
                raise AssertionError('CBF audit and control counts differ')
        return dict(h_mm=mm(now), old_mm=mm(before), primitive_mm=mm(base), windows_changed=changed,
                    crossed=old is not None and before >= 0 > now, events=events)
