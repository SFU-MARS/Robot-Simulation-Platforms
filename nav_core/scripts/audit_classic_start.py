"""Paired static Burger startup audit using the Classic angular increment and 1 cm range noise.

Run with nav_core on PYTHONPATH. This samples visible surfaces and the approach
from the spawn position. It cannot certify full footprint or trajectory coverage.
"""

import argparse

import numpy as np

from nav_core.mapping import OccupancyGrid
from nav_core.mapping.occupancy import stationary_ranges
from nav_core.robots import ROBOTS_DIR, load_profile
from nav_core.safety import make_filter
from nav_core.safety.backup_filter import NoInitialWitness
from nav_core.sim.world import Box, World


def covered_segments(model, units, start, end, disk_radius=None):
    """Prove coverage of closed segments by the union of occupied-cell disks.

    A disk containing both endpoints contains the entire segment. Split
    ambiguous intervals, and count every unresolved case as uncovered.
    """
    radius = model.cell_radius if disk_radius is None else disk_radius
    a, b = units.pos_to_model(start), units.pos_to_model(end)
    covered = np.ones(len(a), dtype=bool)
    ids = np.arange(len(a))
    tree = model.cell_tree
    if tree is None or tree.n == 0:
        return np.zeros(len(a), dtype=bool)
    for depth in range(9):
        mid = .5 * (a + b)
        dist, index = tree.query(mid)
        center = tree.data[index]
        unresolved = (np.maximum(np.linalg.norm(a - center, axis=1),
                                 np.linalg.norm(b - center, axis=1)) > radius)
        # Any midpoint outside the union already disproves coverage.
        covered[ids[dist > radius]] = False
        unresolved &= covered[ids]
        if depth == 8:
            covered[ids[unresolved]] = False
        if not unresolved.any():
            break
        a, b, mid = a[unresolved], b[unresolved], mid[unresolved]
        a, b = np.vstack((a, mid)), np.vstack((mid, b))
        ids = np.tile(ids[unresolved], 2)
    return covered


def audit(seeds, attempts, post, padding, frames):
    profile = load_profile("burger")
    sensor = profile.sensor
    world = World.from_sdf(ROBOTS_DIR.parent / profile.world, sensor.height)
    x = np.array([-.8, -.8, .2])
    pose = profile.sensor_pose(x)
    angles = np.arange(sensor.n_rays) * 0.01749303564429283  # LaserScan.angle_increment
    directions = np.column_stack((np.cos(angles + pose[2]), np.sin(angles + pose[2])))
    if post:
        # A physical 3 mm post on the historical outlier beam, visible to a single ray.
        center = pose[:2] + .134 * directions[178]
        world.boxes.append(Box(center, (.0015, .0015), 0.))
    ranges = world.raycast(pose[:2], angles + pose[2], 3.5)
    visible = ranges < sensor.range
    hits = pose[:2] + ranges[visible, None] * directions[visible]
    toward = x[:2] - hits
    toward /= np.linalg.norm(toward, axis=1, keepdims=True)
    radius = profile.footprint_radius
    samples = np.stack([hits, hits + (radius - .01) * toward, hits + radius * toward])
    points = profile.units.pos_to_model(samples.reshape(-1, 2))
    gate = make_filter(profile, "hj_backup", unknown="free", corners=False)
    gate.cell_padding = padding
    # Test both radial segments and the spans connecting adjacent
    # returns and their tangent probes. Exclude discontinuous jumps.
    close = ((np.diff(np.flatnonzero(visible)) == 1)
             & (np.linalg.norm(np.diff(hits, axis=0), axis=1) <= profile.map.resolution))
    starts = np.vstack((hits, hits[:-1][close], samples[2, :-1][close]))
    ends = np.vstack((samples[2], hits[1:][close], samples[2, 1:][close]))
    gaps = np.zeros(2, int)
    capsule_gaps = np.zeros(2, int)
    # Include isolated hits as zero-length spans. A segment in the union
    # of disks eroded by the footprint has its full footprint dilation
    # inside the original union. Use the actual witness exclusion radius.
    spans = np.vstack((hits, hits[:-1][close]))
    targets = np.vstack((hits, hits[1:][close]))
    accepted = np.zeros(2, int)
    misses = np.zeros((2, 3), int)
    for seed in range(seeds):
        rng = np.random.default_rng(seed)
        grid = OccupancyGrid.from_profile(profile)
        gate.restart()
        for k in range(attempts):
            scans = ranges + rng.normal(0, .01, (frames if k == 0 else 1, len(ranges)))
            scans[scans < sensor.range_min] = np.nan
            scans[scans >= sensor.range] = np.inf
            scan = stationary_ranges(scans)
            grid.integrate_scan(pose, angles, scan, sensor.range, sensor.range_min)
            # Check the actual start gate. Unrelated errors, including a missing
            # free region, must fail this audit rather than trigger retries.
            model = gate.scene(x, grid)
            try:
                gate._start(model, gate.to_model(x))
                ok = True
            except NoInitialWitness:
                ok = False
            final = ok or k + 1 == attempts
            if k == 0 or final:
                uncovered = (model.margin(points) > 0).reshape(3, -1).sum(axis=1)
                if padding is not None:
                    failures = (~covered_segments(model, profile.units, starts, ends)).sum()
                    eroded = model.cell_radius + model.clearance - radius / profile.units.length
                    unresolved = (~covered_segments(model, profile.units, spans, targets, eroded)).sum()
                for i, record in enumerate((k == 0, final)):
                    if record:
                        accepted[i] += ok
                        misses[i] += uncovered
                        if padding is not None:
                            gaps[i] += failures
                            capsule_gaps[i] += unresolved
            if final:
                break
    print("world + post" if post else "world", f"({len(hits)} visible endpoints per seed)")
    if padding is not None:
        print(f"  unresolved continuous segments (initial, bounded): {gaps.tolist()} of {len(starts) * seeds} each")
        print(f"  unresolved footprint capsules at witness clearance (initial, bounded): "
              f"{capsule_gaps.tolist()} of {len(spans) * seeds} each")
    for label, count, missed in zip(("first", "bounded"), accepted, misses):
        print(f"  {label} witness {count}/{seeds}, misses [surface, 1 cm inside, tangent] "
              f"{missed.tolist()} out of {len(hits) * seeds} each")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", type=int, default=100)
    parser.add_argument("--attempts", type=int, default=8)
    parser.add_argument("--frames", type=int, default=7, help="stationary frames in the initial observation")
    parser.add_argument("--legacy", action="store_true", help="disable the continuous cell guard")
    args = parser.parse_args()
    if min(args.seeds, args.attempts, args.frames) < 1:
        parser.error("seeds and attempts must be positive")
    for with_post in (False, True):
        audit(args.seeds, args.attempts, with_post, None if args.legacy else .01, args.frames)
