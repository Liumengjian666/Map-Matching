"""Native DIRECT7 bridge and a bounded, fixed SE(3) chart."""
import ctypes as ct
import numpy as np
from scipy.spatial.transform import Rotation

D = np.ctypeslib.ndpointer(np.float64, flags="C_CONTIGUOUS")
I = np.ctypeslib.ndpointer(np.int32, flags="C_CONTIGUOUS")


class Native:
    def __init__(self, library, target, source):
        self.lib = ct.CDLL(str(library))
        api = dict(open_ndt=([ct.c_char_p, ct.c_char_p], ct.c_void_p),
                   set_subset=([ct.c_void_p, I, ct.c_int], ct.c_int),
                   score_ndt=([ct.c_void_p, D, I], ct.c_double),
                   fit_ndt=([ct.c_void_p, D, I], None),
                   close_ndt=([ct.c_void_p], None))
        for name, (args, result) in api.items():
            entry = getattr(self.lib, name)
            entry.argtypes, entry.restype = args, result
        self.ctx = self.lib.open_ndt(bytes(target), bytes(source))
        if not self.ctx:
            raise ValueError((target, source))
        self.evaluations = 0

    def close(self):
        self.lib.close_ndt(self.ctx)

    def select(self, ids):
        ids = np.ascontiguousarray(ids, dtype=np.int32)
        if not self.lib.set_subset(self.ctx, ids, len(ids)):
            raise ValueError("invalid source mask")

    def score(self, pose):
        count = np.zeros(1, np.int32)
        value = self.lib.score_ndt(self.ctx, np.ascontiguousarray(pose), count)
        self.evaluations += 1
        return value, int(count[0])

    def fit(self, pose):
        out = np.array(pose, dtype=float, order="C", copy=True)
        status = np.zeros(2, np.int32)
        self.lib.fit_ndt(self.ctx, out, status)
        return out, int(status[0]), bool(status[1])


def skew(a):
    x, y, z = a
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


def so3_integral(w):
    a = np.linalg.norm(w)
    K = skew(w)
    if a < 1e-4:
        return np.eye(3) + K / 2 + K @ K / 6
    return np.eye(3) + (1 - np.cos(a)) / a**2 * K + (a - np.sin(a)) / a**3 * K @ K


def delta(x, scale):
    t = np.eye(4)
    w = x[3:] / scale
    t[:3, :3] = Rotation.from_rotvec(w).as_matrix()
    t[:3, 3] = so3_integral(w) @ x[:3]
    return t


def chart(t0, t, scale):
    change = np.linalg.solve(t0, t)
    w = Rotation.from_matrix(change[:3, :3]).as_rotvec()
    return np.r_[np.linalg.solve(so3_integral(w), change[:3, 3]), scale * w]


def transform(p, T):
    return p @ T[:3, :3].T + T[:3, 3]


def bounded_search(objective, initial, bound, steps):
    """A coordinate pattern search. Each trial stays in the supplied chart and box."""
    x = np.array(initial, dtype=float, copy=True)
    lo, hi = (np.asarray(x, dtype=float) for x in bound)
    best = objective(x)
    count = 1
    for step in steps:
        for axis in range(len(x)):
            trials = [(best, x)]
            for sign in (-1, 1):
                y = x.copy()
                y[axis] = np.clip(y[axis] + sign * step, lo[axis], hi[axis])
                if y[axis] != x[axis]:
                    trials.append((objective(y), y))
                    count += 1
            best, x = min(trials, key=lambda trial: trial[0])
    return x, best, count


def rows_at_source(p, normal_world, pose, scale):
    local_normals = normal_world @ pose[:3, :3]
    return np.c_[local_normals, np.cross(p, local_normals) / scale]


def blocks(p, width):
    return np.unique(np.floor(p / width).astype(np.int32), axis=0, return_inverse=True)[1]


def stratified(labels, priorities, budget):
    """Round robin over occupied spatial tiles, ordered by priority within each tile."""
    sequence = np.lexsort((np.arange(len(labels)), -priorities, labels))
    start = np.r_[0, np.flatnonzero(np.diff(labels[sequence])) + 1]
    depth = np.arange(len(sequence)) - np.repeat(start, np.diff(np.r_[start, len(sequence)]))
    return np.sort(sequence[np.lexsort((-priorities[sequence], depth))[:budget]])


def voxel(p, budget):
    # Fixed powers of two. First coverage pass takes actual points nearest their voxel centroids.
    width = 0.05
    while True:
        ids = blocks(p, width)
        count = np.bincount(ids)
        if count.size <= budget:
            break
        width *= 2
    center = np.column_stack([np.bincount(ids, weights=a) / count for a in p.T])
    return stratified(ids, -np.sum((p - center[ids])**2, axis=1), budget)


def quota_random(labels, selection, rng):
    # Draw exactly the same number in every spatial tile as selection.
    quotas = np.bincount(labels[selection], minlength=labels.max()+1)
    order = np.lexsort((rng.random(len(labels)), labels))
    counts = np.bincount(labels)
    ranks = np.arange(len(labels)) - np.repeat(np.r_[0, np.cumsum(counts[:-1])], counts)
    return np.sort(order[ranks < quotas[labels[order]]])


def protected(rows, strong, labels, budget):
    J = rows @ strong
    eigenvalues, E = np.linalg.eigh(J.T @ J)
    Z = (J @ E) / np.sqrt(np.maximum(eigenvalues, 1e-12))
    # Equal quotas by whitened projection direction and spatial tile.
    key = labels * Z.shape[1] + np.argmax(Z**2, axis=1)
    return stratified(key, np.sum(Z**2, axis=1), budget)


def sweep6(rows, basis, budget):
    p = (rows @ basis)**2
    order = np.argsort(-p, axis=0, kind="stable")
    mask = np.zeros(len(p), dtype=bool)
    for i in order.ravel():
        if not mask[i]:
            mask[i] = True
            budget -= 1
            if budget == 0:
                break
    return np.flatnonzero(mask)
