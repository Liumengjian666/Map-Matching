#!/usr/bin/env python3
"""Use separate chronological mapping groups, preserving measured returns."""
import argparse
from pathlib import Path
import csv
import json

import numpy as np
from scipy.spatial import cKDTree


def read_pcd(path):
    with path.open("rb") as file:
        for line in file:
            if line.startswith(b"DATA "):
                if line.strip() != b"DATA binary":
                    raise ValueError(path)
                offset = file.tell()
                break
    return np.memmap(path, mode="r", offset=offset, dtype="<f4").reshape(-1, 4)


def write_pcd(path, values):
    fields = ("x y z" if values.shape[1] == 3 else "x y z intensity")
    n, d = values.shape
    head = ["VERSION .7", "FIELDS " + fields, "SIZE " + " ".join(["4"] * d),
            "TYPE " + " ".join(["F"] * d), "COUNT " + " ".join(["1"] * d),
            f"WIDTH {n}", "HEIGHT 1", f"POINTS {n}", "DATA binary", ""]
    with path.open("wb") as file:
        file.write("\n".join(head).encode())
        np.asarray(values, dtype="<f4").tofile(file)


def representatives(points, step):
    indices = np.floor(points / step).astype(np.int64)
    _, selected = np.unique(indices, axis=0, return_index=True)
    return points[selected]


def planes(tree, points, k, radius):
    dist, ids = tree.query(points, k=k, workers=4)
    neighbors = tree.data[ids]
    mean = neighbors.mean(axis=1)
    centered = neighbors - mean[:, None, :]
    eigen, basis = np.linalg.eigh(centered.transpose(0, 2, 1) @ centered / k)
    return mean, basis[:, :, 0], np.sqrt(np.maximum(0, eigen[:, 0])), (
        (dist[:, -1] <= radius) & (eigen[:, 0] <= 0.20 * eigen[:, 1])
    )


def annular(tree, points):
    ids = tree.query_ball_point(points, r=0.45, workers=4)
    center = np.zeros_like(points)
    normal = np.zeros_like(points)
    rms = np.zeros(len(points))
    valid = np.zeros(len(points), dtype=bool)
    for i, neighbors in enumerate(ids):
        q = tree.data[neighbors]
        q = q[np.linalg.norm(q - points[i], axis=1) >= 0.15]
        if len(q) < 36:
            continue
        center[i] = q.mean(axis=0)
        q = q - center[i]
        eig, basis = np.linalg.eigh(q.T @ q / len(q))
        valid[i] = eig[0] <= 0.20 * eig[1]
        rms[i] = np.sqrt(max(0., eig[0]))
        normal[i] = basis[:, 0]
    return center, normal, rms, valid


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("batches", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--annulus", action="store_true")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    groups = [[], []]
    manifest = []
    for index, file in enumerate(sorted(args.batches.glob("*.pcd"))):
        group = {0: 0, 2: 1}.get(index % 4)
        if group is None:
            continue
        raw = read_pcd(file)
        pts = np.asarray(raw[index % 4::4, :3])
        cross = 0.364 * pts[:, 0] + 0.931 * pts[:, 1]
        legal = np.isfinite(pts).all(axis=1) & (pts[:, 0] > -18) & (pts[:, 0] < 160)
        legal &= (np.abs(cross) < 14) & (np.abs(pts[:, 2]) < 10)
        reduced = representatives(pts[legal], 0.05)
        groups[group].append(reduced)
        manifest.append([index, file.name, "AB"[group], len(raw), int(legal.sum()), len(reduced)])
    a, b = (representatives(np.concatenate(group), 0.05) for group in groups)
    merged = representatives(np.concatenate([a, b]), 0.05)
    for name, pts in (("A", a), ("B", b), ("union_5cm", merged)):
        write_pcd(args.output / f"{name}.pcd", pts)
    ta, tb, broad = map(cKDTree, [a, b, merged])
    parts = []
    diagnostic = []
    for start in range(0, len(a), 8192):
        points = a[start:start + 8192]
        distance, paired = tb.query(points, workers=4)
        other = b[paired]
        ma, na, sa, qa = planes(ta, points, 12, 0.18)
        mb, nb, sb, qb = planes(tb, other, 12, 0.18)
        mc, nc, sc, qc = planes(broad, points, 36, 0.45)
        dot = np.abs(np.einsum("ij,ij->i", na, nb))
        gap = np.abs(np.einsum("ij,ij->i", points - other, na))
        da = np.einsum("ij,ij->i", ma - mc, nc)
        db = np.einsum("ij,ij->i", mb - mc, nc)
        support = qa & qb & (distance <= 0.075) & (gap <= 0.035)
        support &= dot >= np.cos(np.deg2rad(20))
        if args.annulus:
            mc, nc, sc_revised, qc_revised = annular(broad, points[support])
            da[support] = np.einsum("ij,ij->i", ma[support] - mc, nc)
            db[support] = np.einsum("ij,ij->i", mb[support] - mc, nc)
            sc[support] = sc_revised
            qc[support] = qc_revised
        support &= qc
        detail = support & (da * db > 0) & (np.abs(da - db) <= 0.035)
        amplitude = np.minimum(np.abs(da), np.abs(db))
        detail &= (amplitude >= np.maximum(0.025, 2 * sc)) & (amplitude <= 0.15)
        confidence = np.clip(1 - gap / 0.07, 0.5, 1)
        code = np.where(detail, 1 + confidence, np.where(support, confidence, 0))
        parts.append(np.column_stack([points, code]))
        diagnostic.append(np.column_stack([points, distance, gap, dot, sa, sb, sc, da, db, code]))
    coded = np.concatenate(parts)
    metrics = np.concatenate(diagnostic)
    write_pcd(args.output / "structures.pcd", coded)
    np.save(args.output / "metrics.npy", metrics)
    with (args.output / "groups.csv").open("w") as file:
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(["batch", "file", "group", "raw_returns", "sampled_roi", "representatives"])
        writer.writerows(manifest)
    print(json.dumps({"a": len(a), "b": len(b), "union": len(merged),
                      "supported": int((coded[:, 3] > 0).sum()),
                      "micro": int((coded[:, 3] > 1).sum())}))


if __name__ == "__main__":
    main()
