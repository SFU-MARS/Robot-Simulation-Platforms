"""
Discrete-time CBF filter on the HJ value (filter mode ``hj_cbf``), as a ``nav_core.sim`` safety hook.

The barrier is the distance margin of the primitives' union (``Scene.hj_margin``, model length units, lowered at the
corrected corners when ``corners`` is on) minus ``margin``: h(x) = margin_HJ(x) - margin. At every sub-step of the
period the filter predicts one sub-step (exact dynamics) for the nominal control and for a fixed grid of controls,
and keeps the ones that satisfy the discrete-time exponential CBF condition (hj_nav's FI condition)

    h(x+) >= (1 - gamma) h(x),            gamma = alpha * dt in (0, 1]

Among them it applies the one closest to the nominal control (the nominal control itself when it satisfies the
condition; distances with each control scaled by its bound). When none does, it applies the one that maximises h(x+):
the most cautious control the value suggests, so that the filter never gets stuck on the first-order scheme's small
drift (about 0.01 of the value per step on the robot's own greedy path, docs/16 section 16.7). Inside the tube
(h < 0) the condition asks h to recover by a share gamma of the violation every sub-step.

Compared with the classic ``hj`` filter (the nominal rate, or the bang-bang HJ control for the whole period), it changes
the nominal control as little as the condition allows, and gamma sets how fast it may approach the tube. Like ``hj`` it
builds no region and has no backup plan: its safety rests on the value. ``corners`` as for ``hj`` (on for Dubins 3D).

Controls: Dubins 3D, the turn rate on ``n_w`` values in [-1, 1]; Dubins 4D, (a, w) on ``n_a`` x ``n_w`` values; both
plus the nominal control's own values.
"""

from __future__ import annotations

from copy import copy

import numpy as np

from .feasibility import FeasibilityMonitor
from .scene import SceneFilter
from .witness import arc_step

__all__ = ["HJCBFFilter", "cbf_controls"]


def cbf_controls(model, xm, um, n_sub: int, dt: float, gamma: float, margin: float = 0.0, plant=None,
                 n_w: int = 9, n_a: int = 5, *, relax_rate=False, on_failure=None, on_margin=None,
                 maximize_margin=False, window_entry=False, on_entry=None, penalize_slack=False):
    """Controls (model units) of the CBF filter for one period from xm with the nominal control um ((1,) turn rate for
    Dubins 3D, (a, w) with ``plant``, the Dubins 4D model in model units). Returns (controls (n_sub, m), modified,
    infeasible sub-steps). With relax_rate, a strict failure at nonnegative h may choose the nearest
    candidate with nonnegative next h. It still counts as a strict failure. on_failure receives the
    substep, state, h and the best reachable candidate margin before relaxation.
    on_margin observes (h, best strict slack) on every substep, without extra scene queries.
    maximize_margin changes only the choice among strict-feasible candidates.
    window_entry can replace the max-h fallback only after strict failure.
    on_entry records changed actions, without erasing the original failure.
    penalize_slack trades normalized tracking error against squared rate deficit
    only when strict control is infeasible and a nonnegative successor exists."""
    if penalize_slack and (relax_rate or window_entry or dt <= 0 or gamma <= 0):
        raise ValueError("penalize_slack needs positive dt and gamma and no other fallback")
    if window_entry and relax_rate:
        raise ValueError("window_entry and relax_rate are separate fallback policies")
    um = np.atleast_1d(np.asarray(um, float))
    if plant is None:
        hi = np.array([1.0])
        grid = np.linspace(-1.0, 1.0, n_w)[:, None]
        cand = np.unique(np.vstack([grid, um[None]]), axis=0)
    else:
        hi = plant.u_high
        a_vals = np.unique(np.r_[np.linspace(-hi[0], hi[0], n_a), um[0]])
        w_vals = np.unique(np.r_[np.linspace(-hi[1], hi[1], n_w), um[1]])
        cand = np.array([[a, w] for a in a_vals for w in w_vals])
    dist = np.sum(((cand - um[None]) / hi[None]) ** 2, axis=1)
    order = np.argsort(dist, kind="stable")               # the nominal control first, then by distance to it
    cand, dist = cand[order], dist[order]
    z = np.asarray(xm, float).copy()
    out = np.empty((n_sub, len(um)))
    infeasible = 0
    for k in range(n_sub):
        h = float(model.hj_margin(z[None])[0]) - margin
        Z = np.repeat(z[None], len(cand), axis=0)
        if plant is None:
            arc_step(Z, cand[:, 0], dt)
        else:
            Z = plant.step_batch(Z, cand, dt)
        hn = model.hj_margin(Z) - margin
        ok = hn >= (1.0 - gamma) * h
        if on_margin is not None:
            on_margin(h, float(hn.max()) - (1.0 - gamma) * h)
        if ok.any():
            # Stable candidate order breaks ties by proximity to the nominal.
            i = int(np.argmax(hn)) if maximize_margin else int(np.flatnonzero(ok)[0])
        else:
            i = int(np.argmax(hn))
            infeasible += 1
            if on_failure is not None:
                on_failure(k, z.copy(), h, float(hn[i]))
            if window_entry:
                # Both normalized plants have maximum absolute speed one.
                allowed = model.entry_candidates(z, Z, h, hn, gamma, margin, travel=dt)
                if allowed.any():
                    new = int(np.flatnonzero(allowed)[0])
                    if new != i and on_entry is not None:
                        on_entry(k, h, float(hn[i]), float(hn[new]))
                    i = new
            if relax_rate and h >= 0 and hn[i] >= 0:
                i = int(np.flatnonzero(hn >= 0)[0])
            if penalize_slack and h >= 0 and hn[i] >= 0:
                # Speed bound 1 in model units. A deficit of gamma times
                # one substep's maximum travel costs one unit of tracking error.
                eligible = np.flatnonzero(hn >= 0)
                deficit = ((1. - gamma)*h - hn[eligible]) / (gamma*dt)
                i = int(eligible[np.argmin(dist[eligible] + deficit**2)])
        out[k] = cand[i]
        z = Z[i]
    modified = bool(np.any(np.abs(out - um[None]) > 1e-9))
    return out, modified, infeasible


class HJCBFFilter(SceneFilter):
    uses_region = False

    def __init__(self, profile, v0=None, gamma: float = 0.2, margin: float = 0.0, corners: "bool | None" = None,
                 n_w: int = 9, n_a: int = 5, relax_rate: bool = False, monitor: bool = False,
                 guard_on_warning: bool = False, window_entry: bool = False,
                 window_extension: bool = False, primitive_extension: bool = False,
                 penalize_slack: bool = False, **kw):
        if corners is None:                        # as hj: on for Dubins 3D (a 4D window takes 1-6 s, docs/15)
            corners = profile.dynamics == "dubins3d"
        if window_extension and (not corners or relax_rate or window_entry):
            raise ValueError("window_extension requires corners and strict CBF without other fallbacks")
        self.window_extension = window_extension
        if penalize_slack and (relax_rate or window_entry or guard_on_warning):
            raise ValueError("isolate penalize_slack from other fallback and warning policies")
        self.penalize_slack = penalize_slack
        if window_entry and (not corners or relax_rate):
            raise ValueError("window_entry requires corners and strict CBF")
        super().__init__(profile, v0, corners=corners, **kw)
        if primitive_extension and self.v0.encoding != "linear":
            raise ValueError("primitive_extension requires linear V0")
        self.primitive_extension = primitive_extension
        if not 0.0 < gamma <= 1.0:
            raise ValueError(f"gamma (alpha * dt per sub-step) must be in (0, 1], got {gamma}")
        self.gamma, self.margin, self.n_w, self.n_a = gamma, margin, n_w, n_a
        self.margin_model = margin / self.units.length
        self.guard_on_warning = guard_on_warning
        self.guard_active = False
        self.monitor = FeasibilityMonitor() if monitor or guard_on_warning or self.corner_queue == "deadline" else None
        self.risk = None
        self._previous_stale = 0
        self.relax_rate = relax_rate
        self.window_entry = window_entry
        self.entry_changes = 0
        self.entry_events = []
        self.infeasible = 0                        # sub-steps where no control met the condition (max h applied)

    def __call__(self, x, u_nom, grid) -> np.ndarray:
        """ZOH controls for the ``n_sub`` sub-steps of this period: turn rates (rad / s), or (a, w) rows for 4D."""
        return self.apply_scene(x, u_nom, self.scene(x, grid))

    def geometry_audit(self, x, previous=None):
        """After a decision, query both scenes at x. Raw includes frontier but omits corner windows."""
        z = self.to_model(x)[None]
        q = self.model._v0_states(z)
        scale = 1000 * self.units.length

        def mm(value):
            return float((value - self.margin_model) * scale) if np.isfinite(value) else None

        return dict(faces=self._n_obstacle_faces,
                    raw_mm=mm(self.model.primitive_margin(q)[0]),
                    prior_raw_mm=mm(previous.primitive_margin(q)[0]) if previous else None,
                    prior_full_mm=mm(previous.hj_margin(z)[0]) if previous else None)

    def apply_scene(self, x, u_nom, model) -> np.ndarray:
        """Apply the unchanged CBF projection to a scene prepared for this period."""

        if self.window_extension or self.primitive_extension:
            model = copy(model)
            model.window_extension = self.window_extension
            model.primitive_extension = self.primitive_extension
        self.model = model
        # Development ablation. A warning from the previous completed decision
        # changes the objective for one period. No future scene is queried.
        self.guard_active = bool(self.guard_on_warning and self.risk and self.risk["warning"]
                                 and self.risk["forced_drop"])
        margins = [] if self.monitor is not None else None
        self.entry_events = []

        def record_entry(k, h, best, chosen):
            scale = 1000 * self.units.length
            self.entry_events.append(dict(k=k, h_mm=h*scale, best_mm=best*scale, chosen_mm=chosen*scale))

        us, modified, infeasible = cbf_controls(model, self.to_model(x), self.control_to_model(u_nom), self.n_sub,
                                                self.sub_dt, self.gamma, self.margin_model,
                                                self.plant_model if self.four else None, self.n_w, self.n_a,
                                                relax_rate=self.relax_rate, maximize_margin=self.guard_active,
                                                window_entry=self.window_entry, on_entry=record_entry,
                                                penalize_slack=self.penalize_slack,
                                                on_margin=(lambda h, slack: margins.append((h, slack)))
                                                if margins is not None else None)
        self.entry_changes += len(self.entry_events)
        if margins is not None:
            scale = 1000 * self.units.length
            h = margins[0][0] * scale
            stale = self.corner_stale > self._previous_stale
            self._previous_stale = self.corner_stale
            self.risk = self.monitor.update(self.steps * self.profile.ctrl_dt, h, infeasible, stale)
            slack = min(s for _, s in margins) * scale
            self.risk.update(h_mm=h if np.isfinite(h) else None,
                             best_slack_mm=slack if np.isfinite(slack) else None,
                             forced_drop=any(s < self.gamma * m for m, s in margins))
        self.steps += 1
        self.interventions += int(modified)
        self.infeasible += infeasible
        return self.controls_to_phys(us)
