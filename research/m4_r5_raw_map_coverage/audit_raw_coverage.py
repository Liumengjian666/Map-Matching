#!/usr/bin/env python3
"""Exact pointwise coverage audit from the frozen Shield1 mapping capture.

The capture is streamed once into a temporary memmap of world-frame integrated
returns.  A KD-tree is then queried against the pre-registered six F-ID source
pools.  No return/pose from the return traversal is read here.
"""
from __future__ import annotations

import csv
import hashlib
import json
import mmap
import os
import struct
import time
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.spatial import cKDTree


ROOT = Path(__file__).resolve().parents[2]
RUN = ROOT / "run"
RUN.mkdir(exist_ok=True)
CAPTURE = Path("/home/jian/shield1_mechanism_ws/run/prefix/capture.bin")
PCD = Path("/home/jian/shield1_mechanism_ws/run/fixed/prior_ndt_15cm.pcd")
POINTS = Path("/home/jian/m4_exclusive_ws/run/support/support_points.csv")
FTRACE = Path("/home/jian/m4_exclusive_ws/run/support/F.csv")
FRAMES = [75, 2524, 2548, 2557, 2580, 2605]
N_EXPECTED = 56_862_207
EPS_CELL = np.sqrt(3.0) * 0.15


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(8 << 20), b""):
            h.update(block)
    return h.hexdigest()


def read_pcd(path: Path) -> np.ndarray:
    with path.open("rb") as f:
        while f.readline().strip() != b"DATA binary":
            pass
        data = f.read()
    a = np.frombuffer(data, dtype="<f4").reshape(-1, 3)
    return a.astype(np.float64)


def capture_to_memmap():
    xyz_path = RUN / "raw_map_world_xyz.f64"
    sid_path = RUN / "raw_map_scan_id.i32"
    range_path = RUN / "raw_map_range.f32"
    xyz = np.memmap(xyz_path, mode="w+", dtype=np.float64, shape=(N_EXPECTED, 3))
    sid = np.memmap(sid_path, mode="w+", dtype=np.int32, shape=(N_EXPECTED,))
    ranges = np.memmap(range_path, mode="w+", dtype=np.float32, shape=(N_EXPECTED,))
    poses = []
    frame_rows = []
    n, fi, last_stamp = 0, 0, 0
    with CAPTURE.open("rb") as f:
        while True:
            header = f.read(16)
            if not header:
                break
            if len(header) != 16:
                raise RuntimeError(f"truncated header at frame {fi}")
            stamp, stage, count = struct.unpack("=QII", header)
            if stage != 0 or stamp <= last_stamp or count > 300_000:
                raise RuntimeError(f"invalid frozen-map record {fi}: {stamp=} {stage=} {count=}")
            matraw = f.read(16 * 8)
            if len(matraw) != 128:
                raise RuntimeError(f"truncated pose at frame {fi}")
            # Eigen::Matrix4d is column-major in the binary capture.
            pose = np.frombuffer(matraw, dtype="=f8").reshape((4, 4), order="F").copy()
            poses.append(pose)
            payload = f.read(count * 32)
            if len(payload) != count * 32:
                raise RuntimeError(f"truncated points at frame {fi}")
            rec = np.frombuffer(payload, dtype="=f8").reshape(count, 4)
            p = rec[:, :3] @ pose[:3, :3].T + pose[:3, 3]
            xyz[n:n + count] = p
            sid[n:n + count] = fi
            ranges[n:n + count] = rec[:, 3].astype(np.float32)
            frame_rows.append((fi, stamp, count, pose[:3, 3].copy()))
            n += count
            fi += 1
            last_stamp = stamp
            if fi % 400 == 0:
                print(f"streamed {fi} scans, {n:,} returns", flush=True)
    if n != N_EXPECTED:
        raise RuntimeError(f"capture count differs: {n} != {N_EXPECTED}")
    xyz.flush(); sid.flush(); ranges.flush()
    del xyz, sid, ranges
    pd.DataFrame([{"scan_id": i, "stamp_ns": s, "returns": c,
                   "sensor_x": p[0], "sensor_y": p[1], "sensor_z": p[2],
                   "view_x": poses[i][0, 0], "view_y": poses[i][1, 0], "view_z": poses[i][2, 0]}
                  for i, s, c, p in frame_rows]).to_csv(RUN / "mapping_scan_index.csv", index=False)
    return xyz_path, sid_path, range_path, poses, frame_rows


def main():
    t0 = time.time()
    hashes = {str(p): sha256(p) for p in (CAPTURE, PCD, POINTS)}
    print("input hashes", json.dumps(hashes), flush=True)

    qdf = pd.read_csv(POINTS, float_precision="round_trip")
    qdf = qdf[qdf.frame.isin(FRAMES)].copy().reset_index(drop=True)
    if qdf.frame.drop_duplicates().tolist() != FRAMES:
        raise RuntimeError("preregistered frame order mismatch")
    q = qdf[["x", "y", "z"]].to_numpy(np.float64)
    reps = read_pcd(PCD)
    rep_tree = cKDTree(reps)
    rep_dist, rep_idx = rep_tree.query(q, k=1, workers=-1)
    rep_count_10 = rep_tree.query_ball_point(q, r=0.10, return_length=True, workers=-1)
    rep_count_30 = rep_tree.query_ball_point(q, r=0.30, return_length=True, workers=-1)

    xyz_path = RUN / "raw_map_world_xyz.f64"
    sid_path = RUN / "raw_map_scan_id.i32"
    range_path = RUN / "raw_map_range.f32"
    if not (xyz_path.exists() and sid_path.exists() and range_path.exists()):
        xyz_path, sid_path, range_path, poses, scan_rows = capture_to_memmap()
    else:
        index = pd.read_csv(RUN / "mapping_scan_index.csv")
        scan_rows = list(index.itertuples(index=False, name=None))
        with CAPTURE.open("rb") as f:
            poses = []
            while True:
                h = f.read(16)
                if not h: break
                _, _, count = struct.unpack("=QII", h)
                poses.append(np.frombuffer(f.read(128), dtype="=f8").reshape((4, 4), order="F").copy())
                f.seek(count * 32, os.SEEK_CUR)

    xyz = np.memmap(xyz_path, mode="r", dtype=np.float64, shape=(N_EXPECTED, 3))
    sid = np.memmap(sid_path, mode="r", dtype=np.int32, shape=(N_EXPECTED,))
    ranges = np.memmap(range_path, mode="r", dtype=np.float32, shape=(N_EXPECTED,))
    print(f"building raw return KD-tree: {N_EXPECTED:,} rows", flush=True)
    tree_start = time.time()
    tree = cKDTree(xyz, leafsize=32, compact_nodes=True, balanced_tree=True, copy_data=False)
    print(f"raw KD-tree ready in {time.time()-tree_start:.1f}s", flush=True)

    nearest_dist, nearest_idx = tree.query(q, k=1, workers=-1)
    counts_10 = tree.query_ball_point(q, r=0.10, return_length=True, workers=-1)
    counts_30 = tree.query_ball_point(q, r=0.30, return_length=True, workers=-1)
    map_origins = np.asarray([pose[:3, 3] for pose in poses], dtype=np.float64)
    nearest_sid = np.asarray(sid[nearest_idx], dtype=np.int32)
    nearest_ranges = np.asarray(ranges[nearest_idx], dtype=np.float32)
    nearest_view = np.zeros((len(q), 3), dtype=np.float64)
    nearest_world_point = np.asarray(xyz[nearest_idx])
    for i, scan in enumerate(nearest_sid):
        v = nearest_world_point[i] - map_origins[scan]
        norm = np.linalg.norm(v)
        if norm > 0: nearest_view[i] = v / norm

    # Distinct scan support and maximum sensor-origin baseline are evaluated
    # in bounded query batches, to avoid holding all neighborhood lists.
    support_scans = np.zeros(len(q), dtype=np.int32)
    max_baseline = np.zeros(len(q), dtype=np.float32)
    nearest_two_scans = np.full((len(q), 2), -1, dtype=np.int32)
    for start in range(0, len(q), 128):
        end = min(start + 128, len(q))
        neighborhoods = tree.query_ball_point(q[start:end], r=0.30, workers=-1)
        for j, ids in enumerate(neighborhoods):
            if not ids: continue
            scans = np.unique(np.asarray(sid[np.asarray(ids, dtype=np.int64)], dtype=np.int32))
            support_scans[start + j] = len(scans)
            if len(scans):
                nearest_two_scans[start + j, 0] = scans[0]
            if len(scans) > 1:
                nearest_two_scans[start + j, 1] = scans[1]
                origins = map_origins[scans]
                # max pairwise baseline; scan counts are local and small.
                max_baseline[start + j] = np.linalg.norm(origins[:, None, :] - origins[None, :, :], axis=2).max()
    print("support neighborhoods complete", flush=True)

    # Read optimizer-level effective correspondence counts, separately from
    # chart eligibility tested pointwise at the frozen causal seed.
    ft = pd.read_csv(FTRACE, float_precision="round_trip")
    if "frame" not in ft.columns:
        raise RuntimeError(f"unexpected F trace schema: {ft.columns.tolist()}")
    eff_col = next((c for c in ("effective", "effective_points", "match_effective", "used") if c in ft.columns), None)
    frame_effective = dict(zip(ft.frame.astype(int), ft[eff_col].astype(int))) if eff_col else {}
    if eff_col is None:
        print("F.csv columns", ft.columns.tolist(), flush=True)

    out = qdf.copy()
    out["nearest_raw_m"] = nearest_dist
    out["raw_returns_010m"] = counts_10
    out["raw_returns_030m"] = counts_30
    out["raw_distinct_scan_support_030m"] = support_scans
    out["raw_support_baseline_max_m"] = max_baseline
    out["raw_nearest_scan_id"] = nearest_sid
    out["raw_nearest_stamp_ns"] = np.asarray([int(scan_rows[int(s)][1]) for s in nearest_sid], dtype=np.int64)
    out["raw_nearest_range_m"] = nearest_ranges
    out[["raw_view_x", "raw_view_y", "raw_view_z"]] = nearest_view
    out["raw_two_scan_support"] = support_scans >= 2
    out["rep_nearest_m"] = rep_dist
    out["rep_count_010m"] = rep_count_10
    out["rep_count_030m"] = rep_count_30
    out["nearest_rep_x"] = reps[rep_idx, 0]
    out["nearest_rep_y"] = reps[rep_idx, 1]
    out["nearest_rep_z"] = reps[rep_idx, 2]
    out["raw_support_not_represented_by_15cm_030m"] = (counts_30 > 0) & (rep_dist > 0.30)
    # The 15cm centroid cell bound gives a conservative proof that no raw
    # return can be within 0.30m when nearest centroid distance > 0.30+sqrt(3)*.15.
    out["raw_030m_absence_certified_by_15cm_bound"] = rep_dist > (0.30 + EPS_CELL)
    out["ndt_leaf_legal"] = out["class"].isin([2, 3])
    out["bievr_chart_legal"] = out["class"].isin([1, 3])
    out["raw_two_scans_and_030m"] = (counts_30 > 0) & (support_scans >= 2)
    out.to_csv(RUN / "RAW_MAP_COVERAGE.csv", index=False, float_format="%.9g")

    summary_rows = []
    for fr, g in out.groupby("frame", sort=False):
        fr = int(fr)
        row = {"frame": fr, "source_points": len(g), "raw_nearest_p50_m": g.nearest_raw_m.median(),
               "raw_nearest_p95_m": g.nearest_raw_m.quantile(.95),
               "raw_returns_010m": int((g.raw_returns_010m > 0).sum()),
               "raw_returns_030m": int((g.raw_returns_030m > 0).sum()),
               "raw_two_scan_support_030m": int(g.raw_two_scan_support.sum()),
               "raw_supported_but_no_15cm_rep_030m": int(g.raw_support_not_represented_by_15cm_030m.sum()),
               "certified_raw_absent_030m": int(g.raw_030m_absence_certified_by_15cm_bound.sum()),
               "ndt_legal": int(g.ndt_leaf_legal.sum()), "chart_legal": int(g.bievr_chart_legal.sum()),
               "both_absent": int((g["class"] == 0).sum()),
               "both_absent_with_raw_030m": int(((g["class"] == 0) & (g.raw_returns_030m > 0)).sum()),
               "both_absent_with_two_scan_raw_030m": int(((g["class"] == 0) & g.raw_two_scan_support).sum()),
               "both_absent_raw_absence_certified": int(((g["class"] == 0) & g.raw_030m_absence_certified_by_15cm_bound).sum()),
               "optimizer_effective_correspondences": frame_effective.get(fr, -1)}
        summary_rows.append(row)
    pd.DataFrame(summary_rows).to_csv(RUN / "RAW_MAP_COVERAGE_SUMMARY.csv", index=False)
    receipt = {"capture_sha256": hashes[str(CAPTURE)], "pcd_sha256": hashes[str(PCD)],
               "support_points_sha256": hashes[str(POINTS)], "integrated_scans": len(poses),
               "integrated_returns": N_EXPECTED, "temporary_raw_xyz_dtype": "float64 world coordinates",
               "exact_nearest_raw_tree": "scipy cKDTree over all 56,862,207 integrated returns",
               "support_radius_m": .30, "pixel_or_test_gt_used": False,
               "elapsed_s": time.time()-t0}
    (RUN / "RAW_MAP_COVERAGE_RECEIPT.json").write_text(json.dumps(receipt, indent=2)+"\n")
    print(pd.DataFrame(summary_rows).to_string(index=False), flush=True)
    print(json.dumps(receipt, indent=2), flush=True)


if __name__ == "__main__":
    main()
