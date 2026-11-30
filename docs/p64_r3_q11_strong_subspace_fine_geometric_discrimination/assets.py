"""Read public scans and build deterministic mechanism controls."""
from __future__ import annotations
from dataclasses import dataclass
from pathlib import Path
import csv
import json
import sys

import numpy as np

HOME = Path("/home/jian")
Q10 = HOME / "p64_r3_q10_ws"
R1 = Q10 / "run/r1"
Q9 = HOME / "p64_r3_q9_ws/run/pairs"
Q8 = HOME / "p64_r3_q8_ws/run"
Q10B = Q10 / "docs/p64_r3_q10_b_real_failure_fine_geometry"
HERE = Path(__file__).resolve().parent


def read_pcd(path):
    with path.open("rb") as f:
        header = {}
        for line in f:
            items = line.decode().split()
            if items and not items[0].startswith("#"):
                header[items[0]] = items[1:]
            if items and items[0] == "DATA":
                break
        fields = header["FIELDS"]
        if header["DATA"] == ["ascii"]:
            data = np.loadtxt(f, ndmin=2)
        elif header["DATA"] == ["binary"] and all(n == "4" for n in header["SIZE"]):
            data = np.fromfile(f, dtype="<f4").reshape(-1, len(fields))
        else:
            raise ValueError(f"unsupported PCD {path}")
        return np.ascontiguousarray(data[:, [fields.index(k) for k in "xyz"]], dtype=float)


def pcd(path, xyz):
    points = np.asarray(xyz, dtype="<f4").reshape(-1, 3)
    with path.open("wb") as f:
        f.write(("VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
                 f"WIDTH {len(points)}\nHEIGHT 1\nPOINTS {len(points)}\nDATA binary\n").encode())
        points.tofile(f)


def rows(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def write(path, data):
    with path.open("w") as f:
        fields = list(dict.fromkeys(k for row in data for k in row))
        w = csv.DictWriter(f, fields, lineterminator="\n")
        w.writeheader()
        w.writerows(data)


def vector(x):
    return ";".join(f"{k:.12g}" for k in np.asarray(x).ravel())


def matrix(text):
    return np.fromstring(text, sep=";").reshape(4, 4)


@dataclass
class Case:
    name: str
    category: str
    scan: Path
    target: Path
    fine_map: Path
    origin: np.ndarray
    axis_world: np.ndarray | None
    offset: float = 0.


def public_cases(cfg):
    # Only the archived native pose and physical map axis enter trial construction.
    for key in ("W1", "W2", "W3"):
        path = Q9 / key
        seed = np.loadtxt(path / "seed.tsv")
        for offset in cfg["iilabs_stresses_m"]:
            t = seed[:16].reshape(4, 4).copy()
            t[:3, 3] += offset * seed[16:]
            yield Case(f"{key}_{offset:+.2f}", "D_PUBLIC_SCAN_CONTROLLED_WEAK_AXIS", path / "source.pcd",
                       path / "low_target.pcd", path / "dense_target.pcd", t, seed[16:], offset)
    n = cfg["hilti_frame"]
    r = next(r for r in rows(Q10B / "FIRST_FAILURE_DATA_FLOW.csv") if int(r["frame"]) == n)
    yield Case(f"Hilti_{n}", "C_NATURAL_WRONG_MATCH", Q10 / f"run/q10b/clouds/scan_{n:04d}.pcd",
               R1 / "full_map/products/map.pcd", R1 / "full_map/products/geometry_map.pcd",
               matrix(r["t_pred"]), None)


def synthetic(root, signal, seed):
    rng = np.random.default_rng(seed)
    key = f"Control_{'detail' if signal else 'flat'}"
    # Four continuous background panels. Independent uniform samples avoid identical gridding.
    def sampled(n, width):
        faces = []
        for axis in (1, 2):
            for side in (-1, 1):
                p = rng.uniform(-1.3, 1.3, (n, 3))
                p[:, 0] = rng.uniform(-width, width, n)
                p[:, axis] = side * 1.3
                faces.append(p)
        if signal:
            # 8 cm protrusions with axial-facing sides, at asymmetric positions.
            for x, z, w in ((-.59, -.60, .09), (.63, .23, .15), (1.18, .66, .07)):
                for sx in (-1, 1):
                    side = np.c_[np.full(n//9, x+sx*w/2), rng.uniform(1.22, 1.30, n//9),
                                 rng.uniform(z-.16, z+.16, n//9)]
                    faces.append(side)
                faces.append(np.c_[rng.uniform(x-w/2, x+w/2, n//7), np.full(n//7, 1.22),
                                   rng.uniform(z-.16, z+.16, n//7)])
        xyz = np.concatenate(faces)
        return xyz + rng.normal(0, .002, xyz.shape)

    target, scan = sampled(4600, 4.5), sampled(1000, 1.9)
    pcd(root / f"{key}_map.pcd", target)
    pcd(root / f"{key}_source.pcd", scan)
    init = np.eye(4)
    init[:3, 3] = [.30, .04, -.03]
    return Case(key, "E_SYNTHETIC_CONTROL", root / f"{key}_source.pcd",
                root / f"{key}_map.pcd", root / f"{key}_map.pcd", init, np.array([1., 0., 0.]), .30)
