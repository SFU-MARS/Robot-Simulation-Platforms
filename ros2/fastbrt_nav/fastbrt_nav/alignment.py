"""Small scan-to-keyframe corrections to encoder odometry in static scenes.

Raw odometry stays in PoseHistory. A single SE(2) correction maps it into the
estimated map frame. No world file, goal, or simulator pose enters this code.
"""
from collections import deque

import numpy as np
from scipy.spatial import cKDTree


def rotation(theta):
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s], [s, c]])


class ScanAlignment:
    def __init__(self):
        self.angle = 0.
        self.translation = np.zeros(2)
        self.frames = deque(maxlen=16)
        self.tree = None
        self.anchor = None

    def apply(self, odom):
        return np.r_[rotation(self.angle) @ odom[:2] + self.translation, odom[2] + self.angle]

    def inverse_xy(self, point):
        return rotation(-self.angle) @ (point - self.translation)

    def update(self, odom, sensor, angles, ranges):
        """Align against stored local line elements. Ignore discontinuities for
        registration only. All the original ranges still enter the mapper."""
        valid = np.isfinite(ranges) & (ranges >= sensor.range_min) & (ranges < sensor.range)
        if valid.sum() < 30:
            return self.apply(odom)
        direction = np.column_stack((np.cos(angles), np.sin(angles)))
        points = sensor.offset + np.where(valid, ranges, 0.)[:, None] * direction
        pose = self.apply(odom)
        proposal = pose.copy()
        if self.tree is not None:
            for _ in range(4):
                local = points[valid] @ rotation(proposal[2]).T
                predicted = local + proposal[:2]
                d, j = self.tree.query(predicted, distance_upper_bound=max(.055, .055 * sensor.range))
                good = np.isfinite(d)
                if good.sum() < 30:
                    return pose
                normals = self.normals[j[good]]
                residual = ((self.tree.data[j[good]] - predicted[good]) * normals).sum(axis=1)
                jac = np.column_stack((normals, (local[good, 0] * normals[:, 1]
                                                 - local[good, 1] * normals[:, 0])))
                weight = np.minimum(1., .012 / np.maximum(np.abs(residual), 1e-9))
                # Encoder prior keeps motion along an unobservable direction.
                prior = np.diag([5., 5., 1.])
                jt = jac.T * weight
                delta = np.linalg.solve(jt @ jac + prior, jt @ residual - prior @ (proposal - pose))
                proposal += delta
            if np.linalg.norm(proposal[:2] - pose[:2]) > .05 or abs(proposal[2] - pose[2]) > .09:
                return pose
            self.angle = proposal[2] - odom[2]
            self.translation = proposal[:2] - rotation(self.angle) @ odom[:2]

        if self.anchor is None or np.linalg.norm(proposal[:2] - self.anchor) > .10:
            # Estimate tangents over a short angular neighbourhood. Exclude
            # gaps and endpoints where the chord crosses empty space.
            idx = np.arange(4, len(points)-4)
            idx = idx[valid[idx] & valid[idx-4] & valid[idx+4]]
            chord = points[idx+4] - points[idx-4]
            size = np.linalg.norm(chord, axis=1)
            use = (size > .035) & (size < .35)
            normal = np.column_stack((-chord[:, 1], chord[:, 0])) / np.maximum(size[:, None], 1e-9)
            use &= np.abs(((points[idx]-points[idx-4]) * normal).sum(axis=1)) < .025
            if use.sum() >= 20:
                r = rotation(proposal[2])
                self.frames.append((points[idx[use]] @ r.T + proposal[:2], normal[use] @ r.T))
                locations, normals = zip(*self.frames)
                self.tree = cKDTree(np.vstack(locations))
                self.normals = np.vstack(normals)
                self.anchor = proposal[:2].copy()
        return proposal
