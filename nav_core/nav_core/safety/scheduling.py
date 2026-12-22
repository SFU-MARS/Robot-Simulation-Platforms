"""Causal latest-start heuristic for one non-preemptive corner worker."""


def latest_start(distance_m, max_speed, service_s, covers, risk, dt):
    """Seconds left before starting this job, relative to the current dispatch.

    distance_m is the distance to the corner's nominal repair radius. This is
    a geometric scheduling proxy. A previous-tick warning shortens the time
    budget only for windows covering the current position.
    """
    arrival = max(0., distance_m) / max_speed
    if covers and risk:
        if risk.get('warning') and risk.get('eta_s') is not None:
            arrival = min(arrival, max(0., risk['eta_s'] - dt))
        if any(risk.get(k) is not None and risk[k] < 0 for k in ('h_mm', 'best_slack_mm')):
            arrival = 0.
    return arrival - service_s
