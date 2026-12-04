"""Point-to-plane ICP and frozen-pose observability on the corridor replay."""

import argparse
import csv
from pathlib import Path
from time import perf_counter

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def read_pcd(path):
    size = None
    with path.open("rb") as f:
        while True:
            line = f.readline()
            if line.startswith(b"FIELDS "):
                fields = line.split()[1:]
            if line.startswith(b"POINTS "):
                size = int(line.split()[1])
            if line == b"DATA binary\n":
                break
            if not line or line.startswith(b"DATA "):
                raise ValueError(f"expected binary PCD: {path}")
        raw = np.fromfile(f, "<f4").reshape(-1, len(fields))
        if size is not None and len(raw) != size:
            raise ValueError(f"incomplete point cloud: {path}")
        return raw[:, :3].copy()


def voxel(points, leaf):
    ijk = np.floor(points / leaf).astype(np.int32)
    _, ids = np.unique(ijk, axis=0, return_index=True)
    return points[np.sort(ids)]


class Map:
    def __init__(self, points):
        self.points = points
        self.tree = cKDTree(points)
        self.normals = np.empty_like(points)
        self.valid = np.zeros(len(points), bool)
        for start in range(0, len(points), 8192):
            stop = start + 8192
            distances, ids = self.tree.query(points[start:stop], k=16)
            neighbors = points[ids].astype(np.float64)
            neighbors -= neighbors.mean(axis=1, keepdims=True)
            spectrum, vectors = np.linalg.eigh(neighbors.transpose(0, 2, 1) @ neighbors / 16)
            self.normals[start:stop] = vectors[:, :, 0]
            self.valid[start:stop] = (
                (distances[:, -1] <= .70) & (spectrum[:, 0] <= .035**2)
                & (spectrum[:, 1] >= .045**2)
            )

    def linearize(self, scan, rotation, position):
        local = scan @ rotation.T
        estimate = local + position
        distance, index = self.tree.query(estimate)
        mask = (distance <= .40) & self.valid[index]
        target = index[mask]
        normals = self.normals[target].astype(np.float64)
        residual = np.einsum("ij,ij->i", normals, estimate[mask] - self.points[target])
        jacobian = np.column_stack((normals, np.cross(local[mask], normals)))
        return jacobian, residual


def pose(row, prefix):
    m = np.array([[float(row[f"{prefix}{i}{j}"]) for j in range(4)] for i in range(3)])
    return m[:, :3], m[:, 3]


def solve_icp(target, scan, rotation, position):
    updates = 0
    for _ in range(12):
        j, r = target.linearize(scan, rotation, position)
        if len(r) < 30:
            break
        weights = np.minimum(1, .08 / np.maximum(abs(r), 1e-12)) ** .5
        step, _, rank, _ = np.linalg.lstsq(j * weights[:, None], -r * weights, rcond=1e-6)
        if rank < 6 or np.linalg.norm(step[:3]) > 1 or np.linalg.norm(step[3:]) > .35:
            break
        rotation = Rotation.from_rotvec(step[3:]).as_matrix() @ rotation
        position = position + step[:3]
        updates += 1
        if np.linalg.norm(step) < 1e-4:
            break
    j, r = target.linearize(scan, rotation, position)
    return rotation, position, updates, len(r), np.sqrt(np.mean(r*r)) if len(r) else np.nan


def geometry(j):
    h = j.T @ j
    t = h[:3, :3]
    r = h[3:, 3:]
    tr = h[:3, 3:]
    schur = t - tr @ np.linalg.pinv(r, rcond=1e-6, hermitian=True) @ tr.T
    eigen, axes = np.linalg.eigh(schur)
    weak = axes[:, 0]
    weak *= 1 if weak[0] >= 0 else -1
    return (
        list(np.linalg.eigvalsh(t)), list(np.linalg.eigvalsh(r)), list(eigen),
        list(weak), np.degrees(np.arccos(np.clip(abs(weak[0]), 0, 1))),
        max(0, eigen[0]) / max(1e-12, eigen.sum()),
        eigen[-1] / max(1e-12, eigen[0]),
        np.linalg.cond(r), h.ravel().tolist(),
    )


def run(args):
    target = Map(read_pcd(args.map))
    args.output.mkdir()
    with args.trajectory.open() as f:
        trajectory = list(csv.DictReader(f))
    seed = np.loadtxt(args.input / "anchor.tsv")
    rotation, position = Rotation.from_quat(seed[4:8]).as_matrix(), seed[:3]
    with (args.output / "icp.csv").open("w") as f, (args.output / "geometry.csv").open("w") as g:
        icp = csv.writer(f)
        geom = csv.writer(g)
        icp.writerow(["frame", "stamp_ns", "iterations", "associations", "residual_rmse_m",
                      "seconds", "x", "y", "z", "qx", "qy", "qz", "qw"])
        geom.writerow(["frame", "stamp_ns", "protocol", "source_points", "valid_associations",
                       "translation_eigen", "rotation_eigen", "conditioned_translation_eigen",
                       "weak_map_axis", "angle_to_map_x_deg", "weak_information_ratio",
                       "conditioned_translation_condition", "rotation_condition", "information_6x6_row_major"])
        for row in trajectory:
            start = perf_counter()
            frame = int(row["frame"])
            scan = voxel(read_pcd(args.input / f"scan{frame}.pcd"), .20)
            rotation, position, steps, count, error = solve_icp(target, scan, rotation, position)
            icp.writerow([frame, row["stamp_ns"], steps, count, error, perf_counter()-start,
                          *position, *Rotation.from_matrix(rotation).as_quat()])
            if frame % args.geometry_stride:
                continue
            rot, pos = pose(row, "state")
            ranges = np.linalg.norm(scan, axis=1)
            for label, limit in (("N", np.inf), ("R10", 10), ("R5", 5)):
                points = scan[ranges <= limit]
                j, _ = target.linearize(points, rot, pos)
                if len(j) >= 30:
                    geom.writerow([frame, row["stamp_ns"], label, len(points), len(j), *geometry(j)])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("input", "map", "trajectory", "output"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--geometry-stride", type=int, default=5)
    run(parser.parse_args())
