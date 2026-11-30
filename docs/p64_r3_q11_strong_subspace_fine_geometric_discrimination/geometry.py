"""Independent multi-scale PCA and shared candidate point-plane objectives."""
from dataclasses import dataclass
from time import perf_counter

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import cKDTree

from core import delta, transform


@dataclass
class Geometry:
    xyz: np.ndarray

    def __post_init__(self):
        self.tree = cKDTree(self.xyz)

    def describe(self, ids):
        """Use metric neighborhoods independently in scan and map coordinates."""
        xyz = self.xyz[ids]
        features = []
        for radius in (.12, .30):
            counts, normals, curvature, centers, widths = [], [], [], [], []
            for start in range(0, len(xyz), 4096):
                p = xyz[start:start + 4096]
                # Radius queries determine coverage. Limit covariance computation to
                # the nearest 128 for bounded memory and record saturation.
                count = self.tree.query_ball_point(p, radius, return_length=True)
                distance, near = self.tree.query(p, k=min(128, len(self.xyz)), distance_upper_bound=radius)
                valid = np.isfinite(distance)
                n = np.maximum(valid.sum(1), 1)
                support = self.xyz[np.where(valid, near, 0)]
                center = np.einsum("bki,bk->bi", support, valid) / n[:, None]
                centered = (support - center[:, None, :]) * valid[:, :, None]
                cov = centered.transpose(0, 2, 1) @ centered / n[:, None, None]
                eig, U = np.linalg.eigh(cov)
                counts.extend(count)
                normals.extend(U[:, :, 0])
                curvature.extend(np.maximum(eig[:, 0], 0) / np.maximum(eig.sum(1), 1e-12))
                centers.extend(center)
                widths.extend(np.sqrt(np.maximum(eig[:, :2], 0)))
            features.append(tuple(np.asarray(x) for x in (counts, normals, curvature, centers, widths)))
        small, big = features
        offset = np.abs(np.einsum("ij,ij->i", xyz - big[3], big[1]))
        bend = np.abs(np.einsum("ij,ij->i", small[1], big[1]))
        valid = (small[0] >= 6) & (big[0] >= 12) & (small[4][:, 1] >= .012) & (small[4][:, 0] <= .035)
        fine = valid & ((bend < .94) | ((offset >= .025) & (offset <= .18)) |
                        ((big[2] >= .025) & (big[2] <= .20)))
        return dict(normal=small[1], valid=valid, fine=fine, offset=offset, bend=bend,
                    small_count=small[0], big_count=big[0], curvature=big[2])


def take(description, ids):
    return {key: value[ids] for key, value in description.items()}


def blend(source, target, description, pose, radius):
    world = transform(source, pose)
    distance, ids = target.tree.query(world)
    mask = (distance <= radius) & description["valid"][ids]
    return world, ids, mask


def variants(source, source_desc, map_geometry, poses, t0, radius):
    # Query geometry within the search family, then describe unique map locations once.
    near = np.stack([map_geometry.tree.query(transform(source, t))[1] for t in poses])
    base_world = transform(source, t0)
    base_near = map_geometry.tree.query(base_world)[1]
    all_ids = np.unique(np.r_[near.ravel(), base_near])
    desc = map_geometry.describe(all_ids)
    compact = np.searchsorted(all_ids, near)
    base = np.searchsorted(all_ids, base_near)
    q = map_geometry.xyz[near]
    normal = desc["normal"][compact]
    world = np.stack([transform(source, t) for t in poses])
    difference = world - q
    distance = np.linalg.norm(difference, axis=2)
    available = (distance <= radius) & desc["valid"][compact]
    source_normal = np.stack([source_desc["normal"] @ t[:3, :3].T for t in poses])
    agreement = np.abs(np.einsum("kij,kij->ki", normal, source_normal)) >= .80
    magnitude = np.einsum("kij,kij->ki", difference, normal)
    orientation = np.einsum("kij,kij->ki", normal, source_normal)
    # Canonical source-oriented sign for comparing across poses.
    signed = magnitude * np.where(orientation < 0, -1, 1)
    masks = {
        "FULL": available,
        "F0": available & desc["fine"][base] & (np.linalg.norm(base_world-map_geometry.xyz[base_near], axis=1) <= radius),
        "F1": available & desc["fine"][compact],
        "F2": available & desc["fine"][compact] & source_desc["fine"][None] & agreement,
    }
    return dict(near=near, q=q, normal=normal, distance=distance, residual=signed, masks=masks,
                desc=desc, ids=all_ids, agreement=agreement, compact=compact)


def icp(source, geometry, initial, scale, basis, clip, radius, iterations=5):
    """Fixed number of re-associated local robust point-plane updates."""
    t = initial.copy()
    support = 0
    used = 0
    for _ in range(iterations):
        world = transform(source, t)
        dist, ids = geometry.tree.query(world)
        candidate = np.unique(ids[dist < radius])
        desc = geometry.describe(candidate) if len(candidate) else None
        if desc is None:
            break
        use = np.flatnonzero(dist < radius)
        lookup = np.searchsorted(candidate, ids[use])
        use = use[desc["valid"][lookup]]
        support = len(use)
        if support < 12:
            break
        p, q = source[use], geometry.xyz[ids[use]]
        n = desc["normal"][np.searchsorted(candidate, ids[use])]

        def residual(x):
            return np.sum((transform(p, t @ delta(basis @ x, scale)) - q) * n, axis=1)

        r = least_squares(residual, np.zeros(basis.shape[1]), bounds=(-.12, .12),
                          loss="huber", f_scale=clip, max_nfev=8)
        t = t @ delta(basis @ r.x, scale)
        used += r.nfev
        if np.linalg.norm(r.x) < .002:
            break
    return t, support, used
