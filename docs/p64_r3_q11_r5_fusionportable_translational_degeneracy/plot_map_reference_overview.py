#!/usr/bin/env python3
"""Plot a sparse Leica map sample with published trajectories, without alignment."""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def read_map(path: Path, stride: int):
    header = []
    with path.open("rb") as f:
        while True:
            line = f.readline()
            if not line:
                raise ValueError("PCD has no DATA header")
            header.append(line.decode("ascii").strip())
            if line.startswith(b"DATA "):
                mode = line.split()[1].decode("ascii")
                offset = f.tell()
                break
    fields = next(x.split()[1:] for x in header if x.startswith("FIELDS "))
    sizes = list(map(int, next(x.split()[1:] for x in header if x.startswith("SIZE "))))
    types = next(x.split()[1:] for x in header if x.startswith("TYPE "))
    counts = list(map(int, next(x.split()[1:] for x in header if x.startswith("COUNT "))))
    n = int(next(x.split()[1] for x in header if x.startswith("POINTS ")))
    if mode != "binary" or fields[:3] != ["x", "y", "z"]:
        raise ValueError(f"unsupported PCD encoding/fields: {mode}, {fields}")
    dtype_fields, dtype_formats, dtype_offsets = [], [], []
    byte_offset = 0
    for name, size, typ, count in zip(fields, sizes, types, counts):
        scalar = {("F", 4): "<f4", ("F", 8): "<f8", ("U", 4): "<u4", ("I", 4): "<i4"}[(typ, size)]
        dtype_fields.append(name)
        dtype_formats.append((scalar, (count,)) if count > 1 else scalar)
        dtype_offsets.append(byte_offset)
        byte_offset += size * count
    dtype = np.dtype({"names": dtype_fields, "formats": dtype_formats,
                      "offsets": dtype_offsets, "itemsize": byte_offset})
    if byte_offset <= 0:
        raise ValueError("invalid point stride")
    cloud = np.memmap(path, mode="r", dtype=dtype, offset=offset, shape=(n,))
    xyz = np.column_stack([cloud[name][::stride] for name in fields[:3]])
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    return xyz, n, byte_offset


def read_trajectory(path: Path):
    a = np.loadtxt(path, comments="#", usecols=(1, 2, 3), dtype=np.float64)
    return a[np.isfinite(a).all(axis=1)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("map", type=Path)
    ap.add_argument("official", type=Path)
    ap.add_argument("paloc", type=Path)
    ap.add_argument("output", type=Path)
    ap.add_argument("--stride", type=int, default=25)
    args = ap.parse_args()
    xyz, n, point_step = read_map(args.map, args.stride)
    official = read_trajectory(args.official)
    paloc = read_trajectory(args.paloc)
    args.output.parent.mkdir(parents=True, exist_ok=True)

    fig, ax = plt.subplots(figsize=(14, 8), constrained_layout=True)
    image = ax.scatter(xyz[:, 0], xyz[:, 1], c=xyz[:, 2], s=0.12,
                       cmap="terrain", alpha=0.35, rasterized=True)
    ax.plot(official[:, 0], official[:, 1], color="#0877bd", lw=1.5,
            label="Official reference (as published)")
    ax.plot(paloc[:, 0], paloc[:, 1], color="#d44a3a", lw=1.0, ls="--",
            label="PALoc reference (as published)")
    ax.scatter(official[0, 0], official[0, 1], marker="o", s=36, c="#00a86b",
               edgecolors="black", linewidths=0.5, label="Reference start")
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlabel("Published X (m)")
    ax.set_ylabel("Published Y (m)")
    ax.set_title("FusionPortable corridor map sample and references\n"
                 "Raw published coordinates; no transform or alignment applied")
    ax.grid(alpha=0.2)
    ax.legend(loc="best", markerscale=1.5)
    cb = fig.colorbar(image, ax=ax, shrink=0.82)
    cb.set_label("Map Z (m)")
    fig.savefig(args.output, dpi=180)
    print(f"map_points={n} point_stride={point_step} sample_stride={args.stride} "
          f"plotted={len(xyz)} official={len(official)} paloc={len(paloc)}")
    print(f"map_bounds={np.vstack((xyz.min(axis=0), xyz.max(axis=0))).tolist()}")
    print(f"output={args.output} bytes={args.output.stat().st_size}")


if __name__ == "__main__":
    main()
