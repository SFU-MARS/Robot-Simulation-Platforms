"""Causal diagnostics for HJ-CBF. No access to future scans or unfinished windows."""
from collections import deque
from math import isfinite


class FeasibilityMonitor:
    """Track the observed margin in physical mm and seconds, one sample per decision.

    A forecast requires a currently feasible decision. The time to zero is a
    linear extrapolation of recent net depletion, including observed map jumps.
    It is neither a reachable-set computation nor a guarantee of future failure.
    """

    def __init__(self, history_s=0.3, horizon_s=1.0):
        if not all(isfinite(t) and t > 0 for t in (history_s, horizon_s)):
            raise ValueError("history and horizon must be positive and finite")
        self.history_s, self.horizon_s = history_s, horizon_s
        self.samples = deque()

    def update(self, t, h_mm, infeasible, stale):
        if not isfinite(t) or (self.samples and t <= self.samples[-1][0]):
            raise ValueError("expected increasing finite decision times")
        while self.samples and t - self.samples[0][0] > self.history_s + 1e-9:
            self.samples.popleft()
        eta = None
        if h_mm is None or not isfinite(h_mm) or h_mm < 0 or infeasible:
            self.samples.clear()
        else:
            if self.samples:
                t0, h0 = self.samples[0]
                if h0 > h_mm:
                    eta = h_mm * (t - t0) / (h0 - h_mm)
            self.samples.append((t, h_mm))
        warning = eta is not None and eta <= self.horizon_s + 1e-9
        return dict(eta_s=eta, warning=bool(warning), stale_warning=bool(warning and stale))
