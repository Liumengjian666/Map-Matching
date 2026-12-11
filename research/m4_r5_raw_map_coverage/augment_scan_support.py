#!/usr/bin/env python3
"""Attach nearest returns from two distinct mapping scans to each query point."""
from pathlib import Path
import numpy as np
import pandas as pd
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[2]
RUN = ROOT / "run"
N = 56_862_207


def main():
    p = RUN / "RAW_MAP_COVERAGE.csv"
    d = pd.read_csv(p, float_precision="round_trip")
    xyz = np.memmap(RUN / "raw_map_world_xyz.f64", mode="r", dtype=np.float64, shape=(N, 3))
    sid = np.memmap(RUN / "raw_map_scan_id.i32", mode="r", dtype=np.int32, shape=(N,))
    ranges = np.memmap(RUN / "raw_map_range.f32", mode="r", dtype=np.float32, shape=(N,))
    index = pd.read_csv(RUN / "mapping_scan_index.csv").set_index("scan_id")
    origins = index[["sensor_x", "sensor_y", "sensor_z"]].to_numpy(np.float64)
    stamps = index["stamp_ns"].to_numpy(np.int64)
    q = d[["x", "y", "z"]].to_numpy(np.float64)
    tree = cKDTree(xyz, leafsize=32, compact_nodes=True, balanced_tree=True, copy_data=False)
    names = [
        "scan_id", "stamp_ns", "point_distance_m", "range_m",
        "view_world_x", "view_world_y", "view_world_z",
    ]
    out = {f"raw_support_scan{k}_{name}": np.full(len(d), np.nan) for k in (1, 2) for name in names}
    for k in (1, 2):
        out[f"raw_support_scan{k}_scan_id"] = np.full(len(d), -1, dtype=np.int32)
        out[f"raw_support_scan{k}_stamp_ns"] = np.full(len(d), -1, dtype=np.int64)
    view_angle = np.full(len(d), np.nan)
    origin_baseline = np.full(len(d), np.nan)
    for start in range(0, len(d), 128):
        end = min(start + 128, len(d))
        neighborhoods = tree.query_ball_point(q[start:end], r=0.30, workers=-1)
        for local, ids in enumerate(neighborhoods):
            row = start + local
            if not ids:
                continue
            ids = np.asarray(ids, dtype=np.int64)
            delta = xyz[ids] - q[row]
            dist = np.linalg.norm(delta, axis=1)
            scan_ids = np.asarray(sid[ids], dtype=np.int32)
            candidates = []
            for scan in np.unique(scan_ids):
                m = scan_ids == scan
                j_local = np.flatnonzero(m)[np.argmin(dist[m])]
                candidates.append((float(dist[j_local]), int(scan), int(ids[j_local])))
            candidates.sort(key=lambda x: (x[0], x[1]))
            for k, (distance, scan, point_id) in enumerate(candidates[:2], start=1):
                v = xyz[point_id] - origins[scan]
                norm = np.linalg.norm(v)
                if norm > 0:
                    v /= norm
                out[f"raw_support_scan{k}_scan_id"][row] = scan
                out[f"raw_support_scan{k}_stamp_ns"][row] = stamps[scan]
                out[f"raw_support_scan{k}_point_distance_m"][row] = distance
                out[f"raw_support_scan{k}_range_m"][row] = ranges[point_id]
                out[f"raw_support_scan{k}_view_world_x"][row] = v[0]
                out[f"raw_support_scan{k}_view_world_y"][row] = v[1]
                out[f"raw_support_scan{k}_view_world_z"][row] = v[2]
            if len(candidates) >= 2:
                a = np.asarray([out[f"raw_support_scan1_view_world_{c}"][row] for c in "xyz"])
                b = np.asarray([out[f"raw_support_scan2_view_world_{c}"][row] for c in "xyz"])
                view_angle[row] = np.degrees(np.arccos(np.clip(np.dot(a, b), -1.0, 1.0)))
                i, j = candidates[0][1], candidates[1][1]
                origin_baseline[row] = np.linalg.norm(origins[i] - origins[j])
    for k, values in out.items():
        d[k] = values
    d["raw_support_two_nearest_views_angle_deg"] = view_angle
    d["raw_support_two_nearest_origins_baseline_m"] = origin_baseline
    d.to_csv(ROOT / "docs/m4_r5_raw_map_coverage/RAW_MAP_COVERAGE.csv", index=False, float_format="%.9g")
    print(f"wrote {len(d)} point rows; two-scan records={(view_angle >= 0).sum()}")


if __name__ == "__main__":
    main()
