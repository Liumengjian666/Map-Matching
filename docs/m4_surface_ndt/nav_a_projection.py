"""Frozen Nav A point-time projection and binary XYZ PCD I/O."""
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

ORIGIN_NS = 1738775888922851379
ORIGIN_W = np.array([1.4487025737762451, -3.089052200317383, 0.09234485030174255])
LIDAR_IN_BODY = np.array([0., 0., 0.4612])
POINT_LAYOUT = np.dtype({"names": ["x", "y", "z", "timestamp"],
                         "formats": ["<f4", "<f4", "<f4", "<f8"],
                         "offsets": [0, 4, 8, 18], "itemsize": 26})
FIELDS = [(name, off, kind, 1) for name, off, kind in
          (("x", 0, 7), ("y", 4, 7), ("z", 8, 7), ("intensity", 12, 7),
           ("tag", 16, 2), ("line", 17, 2), ("timestamp", 18, 8))]


class Track:
    def __init__(self, ns, positions, quaternions):
        self.ns = np.asarray(ns, dtype=np.int64)
        self.positions = np.asarray(positions, dtype=np.float64)
        if len(ns) < 2 or np.any(np.diff(self.ns) <= 0) or not np.isfinite(self.positions).all():
            raise ValueError("invalid pose series")
        self.slerp = Slerp(self.seconds(self.ns), Rotation.from_quat(quaternions))

    def seconds(self, ns):
        return (ns - self.ns[0]) * 1e-9

    def bracket(self, times):
        right = np.searchsorted(self.ns, times)
        lo = np.clip(right - 1, 0, len(self.ns) - 1)
        hi = np.clip(right, 0, len(self.ns) - 1)
        exact = self.ns[hi] == times
        lo = np.where(exact, hi, lo)
        gap = self.ns[hi] - self.ns[lo]
        age = np.minimum(times - self.ns[lo], self.ns[hi] - times)
        legal = exact | ((right > 0) & (right < len(self.ns)) &
                         (gap <= 150_000_000) & (age <= 50_000_000))
        return lo, hi, legal

    def interpolate(self, times, lo, hi):
        gap = np.maximum(self.ns[hi] - self.ns[lo], 1)
        weight = ((times - self.ns[lo]) / gap)[:, None]
        position = self.positions[lo] + weight * (self.positions[hi] - self.positions[lo])
        return position, self.slerp(self.seconds(times))


def point_times_and_xyz(points):
    stamps = points["timestamp"]
    if not np.isfinite(stamps).all():
        raise ValueError("non-finite point timestamps")
    xyz = np.column_stack([points[axis] for axis in "xyz"]).astype(np.float64)
    return stamps.astype(np.int64), xyz


def project(track, points):
    times, xyz = point_times_and_xyz(points)
    valid_geometry = np.isfinite(xyz).all(axis=1) & (np.einsum("ij,ij->i", xyz, xyz) > 0.20**2)
    lo, hi, legal = track.bracket(times)
    keep = valid_geometry & legal
    if not keep.any():
        return np.empty((0, 3), dtype="<f4"), int(valid_geometry.sum()), int(legal.sum())
    position, rotation = track.interpolate(times[keep], lo[keep], hi[keep])
    transformed = position - ORIGIN_W + rotation.apply(xyz[keep] + LIDAR_IN_BODY)
    return transformed.astype("<f4"), int(valid_geometry.sum()), int(legal.sum())


def pcd_header(count):
    return ("# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\n"
            "FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
            f"WIDTH {count:<16d}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
            f"POINTS {count:<16d}\nDATA binary\n").encode("ascii")
