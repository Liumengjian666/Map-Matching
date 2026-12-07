#!/usr/bin/env python3
"""Inspect official reference files without fitting either track to the other."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


def measure(path):
    data = np.loadtxt(path, ndmin=2)
    if data.shape[1] != 8 or not np.isfinite(data).all():
        raise ValueError(f"unexpected reference format: {path}")
    stamp, pos = data[:, 0], data[:, 1:4]
    dt = np.diff(stamp)
    if np.any(dt <= 0):
        raise ValueError(f"non-monotonic timestamps: {path}")
    identity_only = np.all(data[:, 4:] == [0., 0., 0., 1.])
    return pos, {
        "file": path.name, "bytes": path.stat().st_size,
        "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        "samples": len(pos), "start_unix_s": stamp[0], "end_unix_s": stamp[-1],
        "duration_s": stamp[-1] - stamp[0],
        "median_dt_ms": np.median(dt) * 1000, "max_dt_ms": np.max(dt) * 1000,
        "path_length_m": np.linalg.norm(np.diff(pos, axis=0), axis=1).sum(),
        "first_xyz_m": pos[0].tolist(), "last_xyz_m": pos[-1].tolist(),
        "orientation_is_identity_placeholder": bool(identity_only)
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("smooth", type=Path)
    parser.add_argument("dynamic", type=Path)
    args = parser.parse_args()
    smooth, smooth_stats = measure(args.smooth)
    dynamic, dynamic_stats = measure(args.dynamic)
    _, _, vt = np.linalg.svd(smooth - smooth.mean(axis=0), full_matrices=False)
    axis = vt[0]
    if (smooth[np.argmin(smooth[:, 0])] - smooth[0]) @ axis < 0:
        axis = -axis
    smooth_along = (smooth - smooth[0]) @ axis
    dynamic_along = (dynamic - smooth[0]) @ axis
    starts_offset = np.linalg.norm(smooth[0] - dynamic[0])
    results = {
        "smooth": smooth_stats, "dynamic": dynamic_stats,
        "raw_coordinate_start_separation_m": starts_offset,
        "smooth_track_principal_axis_xyz": axis.tolist(),
        "smooth_axis_interval_m": [smooth_along.min(), smooth_along.max()],
        "dynamic_axis_interval_m": [dynamic_along.min(), dynamic_along.max()],
        "note": "Raw shared-frame hypothesis only. Axis extent is not frozen-map coverage."
    }
    print(json.dumps(results, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
