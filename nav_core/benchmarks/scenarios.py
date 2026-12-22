"""Offline scenario construction. Only the evaluator sees the reference path."""
import argparse
from collections import Counter
from dataclasses import asdict
from hashlib import sha256
from itertools import product
import json
from pathlib import Path

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra
import yaml

from experiments.filter_batch import GAPS, worlds
from nav_core.robots import ROBOTS_DIR, load_profile

ROOT = Path(__file__).resolve().parent


def digest(path):
    with open(path, 'rb') as f:
        h = sha256()
        for buf in iter(lambda: f.read(1048576), b''):
            h.update(buf)
        return h.hexdigest()


def geometry_hash(world):
    return sha256(json.dumps([asdict(b) for b in world.boxes], sort_keys=True).encode()).hexdigest()


class Reference:
    """Grid distance heuristic + bounded kinodynamic beam search, independent of MPPI/HJ."""
    def __init__(self, profile, world, config):
        self.p, self.world, self.cfg = profile, world, config
        self.model = profile.model
        self.robot = config['robots'][profile.name]
        self.dt = self.robot['reference_dt']
        self.radius = profile.footprint_radius
        self.res = profile.map.resolution
        self.origin, size = world.bounds()
        self.shape = tuple(np.ceil(np.asarray(size) / self.res).astype(int))
        cells = np.indices(self.shape).reshape(2, -1).T
        self.xy = self.origin + (cells + 0.5) * self.res
        # Entire grid cells inside this mask have collision-free centres.
        free = world.distance(self.xy) > self.radius + self.res / np.sqrt(2)
        self.free = free.reshape(self.shape)
        ids = np.arange(len(cells)).reshape(self.shape)
        src, dst = [], []
        for axis in (0, 1):
            a, b = np.swapaxes(ids, 0, axis)[:-1], np.swapaxes(ids, 0, axis)[1:]
            ok = free[a] & free[b]
            src.extend(a[ok])
            dst.extend(b[ok])
        self.graph = coo_matrix((np.full(len(src), self.res), (src, dst)),
                                shape=(len(cells), len(cells))).tocsr()
        turns = np.linspace(-self.model.w_max, self.model.w_max, 5)
        if self.model.n_state == 3:
            self.actions = turns[:, None]
            vmax = self.model.v
        else:
            self.actions = np.asarray(list(product([-self.model.a_max, 0, self.model.a_max], turns)))
            vmax = max(abs(self.model.v_min), self.model.v_max)
        # Distance to obstacles is 1-Lipschitz. Cover the distance to the nearest sample.
        self.substeps = int(np.ceil(vmax * self.dt / self.res))
        self.slack = vmax * self.dt / (2 * self.substeps)

    def indices(self, xy):
        return np.floor((xy - self.origin) / self.res).astype(int)

    def heuristic(self, start, goal):
        a, b = self.indices(np.array([start[:2], goal]))
        if np.any(np.minimum(a, b) < 0) or np.any(np.maximum(a, b) >= self.shape):
            return None
        if not self.free[tuple(a)] or not self.free[tuple(b)]:
            return None
        distances = dijkstra(self.graph, directed=False, indices=np.ravel_multi_index(b, self.shape))
        grid = distances.reshape(self.shape)
        return grid if np.isfinite(grid[tuple(a)]) else None

    def advance(self, z, u):
        points = []
        for _ in range(self.substeps):
            z = self.model.step_batch(z, u, self.dt / self.substeps)
            points.append(z[:, :2])
        margin = self.world.distance(np.vstack(points)).reshape(self.substeps, -1).min(axis=0) - self.radius
        return z, margin

    def search(self, start, goal, grid):
        states = start[None]
        plans = np.empty((1, 0), int)
        # Retain distinct position, heading and speed bins at each depth.
        bins = np.array([self.res, self.res, np.pi / 12, 0.1])[:len(start)]
        for _ in range(min(int(self.cfg['t_max'] / self.dt), 120)):
            parents = np.repeat(np.arange(len(states)), len(self.actions))
            actions = np.tile(np.arange(len(self.actions)), len(states))
            new, margin = self.advance(states[parents], self.actions[actions])
            xy = new[:, :2]
            i, j = self.indices(xy).T
            valid = np.flatnonzero((margin > self.slack) & (i >= 0) & (j >= 0)
                                   & (i < self.shape[0]) & (j < self.shape[1]))
            dist = np.linalg.norm(xy - goal, axis=1)
            hit = valid[dist[valid] <= self.robot['goal_radius']]
            if len(hit):
                k = hit[0]
                return [*plans[parents[k]].tolist(), int(actions[k])]
            scores = grid[i[valid], j[valid]] + 0.1 * dist[valid]
            order = valid[np.argsort(scores, kind='stable')]
            order = order[np.isfinite(grid[i[order], j[order]])]
            if not len(order):
                break
            _, first = np.unique(np.rint(new[order] / bins), axis=0, return_index=True)
            keep = order[np.sort(first)[:self.cfg['sampling']['beam']]]
            states = new[keep]
            plans = np.column_stack([plans[parents[keep]], actions[keep]])
        return None

    def validate(self, case):
        start, goal = np.asarray(case['start']), np.asarray(case['goal'])
        if start.shape != (self.model.n_state,) or goal.shape != (2,) or not np.isfinite(np.r_[start, goal]).all():
            raise ValueError('invalid state')
        if len(start) == 4 and start[3] != self.robot['initial_speed']:
            raise ValueError('wrong initial speed')
        clearance = self.world.distance(np.array([start[:2], goal])) - self.radius
        if (clearance[0] <= self.cfg['sampling']['start_clearance'] or clearance[1] <= self.robot['goal_radius']
                or np.linalg.norm(start[:2] - goal) < self.cfg['sampling']['min_distance']):
            raise ValueError('invalid endpoint geometry')
        if self.heuristic(start, goal) is None:
            raise ValueError('disconnected')
        ids = np.asarray(case['reference'])
        if (not len(ids) or ids.ndim != 1 or ids.dtype.kind not in 'iu' or ids.min() < 0
                or ids.max() >= len(self.actions) or len(ids)*self.dt > self.cfg['t_max']):
            raise ValueError('invalid reference')
        # Replay from the saved initial state, independently of search and its pruning.
        path = [start]
        for u in self.actions[ids]:
            path.append(self.model.step(path[-1], u, self.dt))
        path = np.asarray(path)
        end, margin = self.advance(path[:-1], self.actions[ids])
        if (not np.allclose(end, path[1:]) or margin.min() <= self.slack
                or np.linalg.norm(path[-1, :2] - goal) > self.robot['goal_radius']):
            raise ValueError('reference failed replay')
        return float(np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1).sum())


def schedule(profile, cfg, split):
    for family in cfg['robots'][profile.name]['families']:
        count = cfg['per_family'][split]
        for k in range(count):
            if family == 'gaps':
                gaps = GAPS[profile.dynamics]
                yield f'gap{gaps[k % len(gaps)]:g}'
            else:
                yield family


def forward_config(cfg):
    """Inherit the QBot study without changing the archived two-robot protocols."""
    profile = load_profile('qbot_forward').require_ready()
    speed = profile.phys['v_min']
    if speed <= 0:
        raise ValueError('expected positive speed floor')
    settings = dict(cfg['robots']['qbot'], initial_speed=speed)
    return dict(cfg, robots=dict(cfg['robots'], qbot_forward=settings))


def replication_manifest(robot, split, cfg):
    """Select the one pre-generated replication, keeping historical IDs within each set."""
    if split != 'test' or cfg['seed'] != 42:
        raise ValueError('replication requires the seed-42 protocol and the full test split')
    path = ROOT/'scenarios'/'seed43'/f'{robot}_test.json'
    if json.loads(path.read_text()).get('seed') != 43:
        raise ValueError('missing replication seed')
    if robot == 'qbot_forward':
        cfg = forward_config(cfg)
    return path, dict(cfg, seed=43)


def case_seeds(profile, cfg, split, index):
    seeds = np.random.SeedSequence([cfg['seed'], profile.model.n_state, int(split == 'test'), index])
    return tuple(map(int, seeds.generate_state(3)))


def generate(profile, cfg, split):
    ws = worlds(profile)
    planners, cases, rejected = {}, [], Counter()
    robot = cfg['robots'][profile.name]
    for index, name in enumerate(schedule(profile, cfg, split)):
        spec = ws[name]
        if name not in planners:
            planners[name] = Reference(profile, spec['w'], cfg)
        ref = planners[name]
        seed, mppi, lidar = case_seeds(profile, cfg, split, index)
        rng = np.random.default_rng(seed)
        for _ in range(cfg['sampling']['max_attempts']):
            a, b = rng.uniform(*spec['xy'], size=(2, 2))
            if 'xs' in spec:
                a[0] = rng.uniform(*spec['xs'])
                b[0] = -rng.uniform(*spec['xs'])
            margins = ref.world.distance(np.array([a, b])) - ref.radius
            if (margins[0] <= cfg['sampling']['start_clearance'] or margins[1] <= robot['goal_radius']
                    or np.linalg.norm(a-b) < cfg['sampling']['min_distance']):
                rejected['geometry'] += 1
                continue
            start = np.r_[a, rng.uniform(-np.pi, np.pi)]
            if profile.model.n_state == 4:
                start = np.r_[start, robot['initial_speed']]
            grid = ref.heuristic(start, b)
            if grid is None:
                rejected['connectivity'] += 1
                continue
            plan = ref.search(start, b, grid)
            if plan is None:
                rejected['reference_unresolved'] += 1
                continue
            case = dict(id=f'{profile.name}_{split}_{index:03}', world=name, start=start.tolist(),
                        goal=b.tolist(), scenario_seed=seed, mppi_seed=mppi, lidar_seed=lidar, reference=plan)
            case['reference_chord_m'] = round(ref.validate(case), 6)
            cases.append(case)
            break
        else:
            raise RuntimeError(f'could not generate {name} case {index}: {rejected}')
    return dict(robot=profile.name, split=split, version=cfg['version'], rejected=dict(rejected),
                profile_sha256=digest(ROBOTS_DIR / f'{profile.name}.yaml'),
                worlds={n: geometry_hash(r.world) for n, r in planners.items()}, cases=cases)


def validate_set(data, profile, cfg, split):
    if (data['robot'], data['split'], data['version'], data['profile_sha256']) != (
            profile.name, split, cfg['version'], digest(ROBOTS_DIR / f'{profile.name}.yaml')):
        raise ValueError('scenario/profile mismatch')
    ws = worlds(profile)
    refs = {}
    if [c['world'] for c in data['cases']] != list(schedule(profile, cfg, split)):
        raise ValueError('wrong world allocation')
    for i, c in enumerate(data['cases']):
        if (c['scenario_seed'], c['mppi_seed'], c['lidar_seed']) != case_seeds(profile, cfg, split, i):
            raise ValueError('case seeds do not match the protocol')
        name = c['world']
        if name.startswith('gap') and not (c['start'][0] < 0 < c['goal'][0]):
            raise ValueError('gap scenario must cross the wall')
        if name not in refs:
            if geometry_hash(ws[name]['w']) != data['worlds'][name]:
                raise ValueError('world changed')
            refs[name] = Reference(profile, ws[name]['w'], cfg)
        if c['id'] != f'{profile.name}_{split}_{i:03}' or abs(refs[name].validate(c)-c['reference_chord_m']) > 1e-6:
            raise ValueError('id or reference mismatch')


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--robot', choices=['burger','qbot','qbot_forward'], required=True)
    ap.add_argument('--split', choices=['dev','test'], required=True)
    ap.add_argument('--validate', action='store_true')
    ap.add_argument('--directory', type=Path, default=ROOT/'scenarios')
    args = ap.parse_args()
    cfg = yaml.safe_load((ROOT/'v1.yaml').read_text())
    p = load_profile(args.robot)
    if args.robot == 'qbot_forward':
        if args.split != 'test':
            ap.error('forward replication uses test only')
        cfg = dict(forward_config(yaml.safe_load((ROOT/'study.yaml').read_text())), seed=43)
        if args.directory == ROOT/'scenarios':
            args.directory /= 'seed43'
    dest = args.directory/f'{args.robot}_{args.split}.json'
    if not args.validate:
        if dest.exists():
            ap.error('will not overwrite an existing manifest, choose another --directory')
        args.directory.mkdir(parents=True, exist_ok=True)
        data = generate(p, cfg, args.split)
        if args.robot == 'qbot_forward':
            data['seed'] = cfg['seed']
            validate_set(data, p, cfg, args.split)
        with dest.open('x') as f:
            json.dump(data, f, indent=2)
            f.write('\n')
    data = json.loads(dest.read_text())
    validate_set(data, p, cfg, args.split)
    print(dest.name, len(data['cases']), data['rejected'])
