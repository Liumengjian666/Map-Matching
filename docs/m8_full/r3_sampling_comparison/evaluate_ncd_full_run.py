#!/usr/bin/env python3
"""Offline-only evaluation for the full conditional Newer College Short run.

The online nodes never consume this script's reference inputs. The caller must
freeze runtime output hashes before running it; no trajectory alignment is done.
"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def sha256(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def read_dicts(path):
    with Path(path).open(newline="") as f:
        return list(csv.DictReader(f))


def summarize(values):
    a = np.asarray(values, dtype=float)
    if not len(a):
        return None
    return {"rmse": float(np.sqrt(np.mean(a * a))),
            "mean": float(np.mean(a)), "median": float(np.median(a)),
            "p95": float(np.percentile(a, 95)), "max": float(np.max(a))}


def interpolate_pose(t, stamps, pos, rot):
    i = int(np.searchsorted(stamps, t, side="left"))
    if i < len(stamps) and int(stamps[i]) == int(t):
        return pos[i].copy(), rot[i]
    if i == 0 or i == len(stamps):
        raise ValueError("pose interpolation requested outside reference support")
    alpha = (int(t) - int(stamps[i - 1])) / float(int(stamps[i]) - int(stamps[i - 1]))
    p = pos[i - 1] * (1.0 - alpha) + pos[i] * alpha
    r = Slerp([0.0, 1.0], rot[[i - 1, i]])([alpha])[0]
    return p, r


def load_reference(path, manifest):
    rows = list(csv.reader(Path(path).open(newline="")))
    expected = ["sec", "nsec", "x", "y", "z", "qx", "qy", "qz", "qw"]
    if [x.strip().lstrip("#") for x in rows[0]] != expected:
        raise ValueError(f"unexpected reference header: {rows[0]}")
    stamps, p, q = [], [], []
    for r in rows[1:]:
        if not r:
            continue
        stamps.append(int(r[0]) * 1_000_000_000 + int(r[1]))
        p.append([float(x) for x in r[2:5]])
        q.append([float(x) for x in r[5:9]])
    stamps = np.asarray(stamps, dtype=np.int64)
    p = np.asarray(p, dtype=float)
    q = np.asarray(q, dtype=float)
    if len(stamps) < 2 or np.any(np.diff(stamps) <= 0):
        raise ValueError("reference timestamps are not strictly increasing")
    if not np.all(np.isfinite(p)) or not np.all(np.isfinite(q)):
        raise ValueError("reference contains non-finite values")
    qnorm = np.linalg.norm(q, axis=1)
    if np.max(np.abs(qnorm - 1.0)) > 1e-4:
        raise ValueError("reference quaternion norm exceeds the frozen tolerance")
    rot = Rotation.from_quat(q)
    T_B_C = np.asarray(manifest["T_B_C"], dtype=float)
    T_C_I = np.asarray(manifest["T_C_I"], dtype=float)
    T_I_L = np.asarray(manifest["T_I_L"], dtype=float)
    T_B_L = T_B_C @ T_C_I @ T_I_L
    R_B_L = Rotation.from_matrix(T_B_L[:3, :3])
    p_l = p + rot.apply(np.broadcast_to(T_B_L[:3, 3], p.shape))
    r_l = rot * R_B_L
    return stamps, p_l, r_l


def load_estimate(rows, source):
    selected = [r for r in rows if r["source"] == source]
    selected.sort(key=lambda r: int(r["stamp_ns"]))
    stamps = np.asarray([int(r["stamp_ns"]) for r in selected], dtype=np.int64)
    p = np.asarray([[float(r[k]) for k in ("px", "py", "pz")] for r in selected], dtype=float)
    q = np.asarray([[float(r[k]) for k in ("qx", "qy", "qz", "qw")] for r in selected], dtype=float)
    if len(stamps) == 0 or np.any(np.diff(stamps) <= 0):
        raise ValueError(f"empty or non-monotonic {source} output")
    return selected, stamps, p, Rotation.from_quat(q)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", type=Path, required=True)
    ap.add_argument("--gt", type=Path, required=True)
    ap.add_argument("--frame-manifest", type=Path, required=True)
    ap.add_argument("--output-dir", type=Path, required=True)
    args = ap.parse_args()
    run = args.run_dir
    out = args.output_dir
    out.mkdir(parents=True, exist_ok=True)
    trajectory = run / "localization_trajectory.csv"
    receipts_path = run / "publisher_receipts.csv"
    frozen = run / "results_frozen.sha256"
    if not frozen.is_file():
        raise RuntimeError("freeze runtime output hashes before offline reference evaluation")
    expected = {}
    for line in frozen.read_text().splitlines():
        digest, name = line.split("  ", 1)
        expected[str((run / name).resolve())] = digest
    for path in (trajectory, receipts_path, run / "ndt_diagnostics.csv"):
        if expected.get(str(path.resolve())) != sha256(path):
            raise RuntimeError(f"runtime output changed after hash freeze: {path}")

    manifest = json.loads(args.frame_manifest.read_text())
    expected_gt = manifest.get("hashes", {}).get(str(args.gt))
    if expected_gt and expected_gt != sha256(args.gt):
        raise RuntimeError("reference checksum differs from frozen P43 manifest")
    gt_t, gt_p, gt_r = load_reference(args.gt, manifest)
    receipts = read_dicts(receipts_path)
    if len(receipts) != 15301:
        raise ValueError(f"expected all 15,301 scans, got {len(receipts)}")
    scan_t = np.asarray([int(r["scan_stamp_ns"]) for r in receipts], dtype=np.int64)
    if np.any(np.diff(scan_t) <= 0):
        raise ValueError("scan sequence is not strictly chronological")
    traj_rows = read_dicts(trajectory)
    for source in ("NDT", "EKF_CORRECTED"):
        source_stamps = sorted(int(r["stamp_ns"]) for r in traj_rows if r["source"] == source)
        if len(source_stamps) != 15301 or np.any(np.diff(source_stamps) <= 0):
            raise ValueError(f"{source} must have exactly one strictly ordered output per scan")

    metrics = {"protocol": "conditional Base-axis, map-related reference; no alignment",
               "reference_online": False, "scan_count": len(receipts),
               "scan_start_ns": int(scan_t[0]), "scan_end_ns": int(scan_t[-1]),
               "reference_samples": int(len(gt_t)), "map_updated": False,
               "per_trajectory_alignment": False, "sources": {}}
    error_rows = []
    plot_data = {}
    for source in ("NDT", "EKF_CORRECTED"):
        selected, est_t, est_p, est_r = load_estimate(traj_rows, source)
        mask = (est_t >= gt_t[0]) & (est_t <= gt_t[-1])
        paired = np.flatnonzero(mask)
        if not len(paired):
            raise ValueError(f"no reference-covered samples for {source}")
        e_pos, e_rot, stamps = [], [], []
        for j in paired:
            gp, gr = interpolate_pose(int(est_t[j]), gt_t, gt_p, gt_r)
            e_pos.append(float(np.linalg.norm(est_p[j] - gp)))
            e_rot.append(float((gr.inv() * est_r[j]).magnitude() * 180.0 / math.pi))
            stamps.append(int(est_t[j]))
            error_rows.append({"source": source, "stamp_ns": int(est_t[j]),
                               "relative_sec": (int(est_t[j]) - int(scan_t[0])) * 1e-9,
                               "position_error_m": e_pos[-1], "orientation_error_deg": e_rot[-1]})
        e_pos = np.asarray(e_pos)
        e_rot = np.asarray(e_rot)
        # One-second relative pose errors; all queried times must be inside both supports.
        et, ep = est_t[paired], est_p[paired]
        er = est_r[paired]
        end_ns = min(int(et[-1]), int(gt_t[-1]))
        rpe_p, rpe_r = [], []
        t0 = int(max(et[0], gt_t[0]))
        while t0 + 1_000_000_000 <= end_ns:
            t1 = t0 + 1_000_000_000
            ep0, er0 = interpolate_pose(t0, et, ep, er)
            ep1, er1 = interpolate_pose(t1, et, ep, er)
            gp0, gr0 = interpolate_pose(t0, gt_t, gt_p, gt_r)
            gp1, gr1 = interpolate_pose(t1, gt_t, gt_p, gt_r)
            d_ep = er0.inv().apply(ep1 - ep0)
            d_gp = gr0.inv().apply(gp1 - gp0)
            rpe_p.append(float(np.linalg.norm(d_ep - d_gp)))
            rpe_r.append(float(( (gr0.inv() * gr1).inv() * (er0.inv() * er1)).magnitude() * 180.0 / math.pi))
            t0 = t1
        # Events use scan-time spacing and the frozen >0.5m for >=1s rule.
        rel_t = (np.asarray(stamps, dtype=np.int64) - int(scan_t[0])) * 1e-9
        sample_period = float(np.median(np.diff(rel_t))) if len(rel_t) > 1 else 0.0
        severe = e_pos > 0.5
        events = []
        start = None
        for i, yes in enumerate(severe):
            if yes and start is None:
                start = i
            if start is not None and (not yes or i == len(severe) - 1):
                stop = i if not yes else i + 1
                duration = float(rel_t[stop - 1] - rel_t[start] + sample_period) if stop - start > 1 else 0.0
                if duration >= 1.0:
                    events.append({"start_sec": float(rel_t[start]), "end_sec": float(rel_t[stop - 1]),
                                   "duration_sec": duration})
                start = None
        metrics["sources"][source] = {
            "output_samples": int(len(selected)), "reference_paired_samples": int(len(paired)),
            "output_reference_coverage": float(len(paired) / len(selected)),
            "position_error_m": summarize(e_pos), "orientation_error_deg": summarize(e_rot),
            "rpe_1s_position_m": summarize(rpe_p), "rpe_1s_rotation_deg": summarize(rpe_r),
            "severe_events_gt_0_5m_duration_ge_1s": events,
            "first_position_error_m": float(e_pos[0]), "last_paired_position_error_m": float(e_pos[-1]),
            "first_stamp_ns": int(est_t[paired[0]]), "last_paired_stamp_ns": int(est_t[paired[-1]])}
        plot_data[source] = (rel_t, e_pos)

    # Core runtime is the measured NDT align time; wall throughput includes the causal gate/transport.
    ndt_ms = np.asarray([float(r["ndt_align_ms"]) for r in receipts], dtype=float)
    publish = np.asarray([float(r["wall_publish_sec"]) for r in receipts], dtype=float)
    ekf_ack = np.asarray([float(r["wall_ekf_ack_sec"]) for r in receipts], dtype=float)
    ack_ms = (ekf_ack - publish) * 1000.0
    wall_span = float(ekf_ack[-1] - publish[0]) if len(receipts) > 1 else 0.0
    metrics["runtime"] = {
        "ndt_align_ms": summarize(ndt_ms), "publish_to_ekf_ack_ms": summarize(ack_ms),
        "wall_elapsed_sec_from_first_publish_to_last_ack": wall_span,
        "causal_replay_throughput_hz": float(len(receipts) / wall_span) if wall_span > 0 else None,
        "ndt_converged_scans": int(sum(r["ndt_converged"] == "1" for r in receipts)),
        "diagnostic_ack_scans": int(sum(r["ndt_diagnostic_ack"] == "1" for r in receipts)),
        "ekf_ack_scans": int(sum(r["ekf_correction_ack"] == "1" for r in receipts))}

    with (out / "NCD_FULL_ERROR_TIMESERIES.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=["source", "stamp_ns", "relative_sec", "position_error_m", "orientation_error_deg"], lineterminator="\n")
        writer.writeheader()
        writer.writerows(error_rows)
    with (out / "NCD_FULL_RUNTIME.csv").open("w", newline="") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(["metric", "value"])
        for k, v in metrics["runtime"].items():
            writer.writerow([k, json.dumps(v, separators=(",", ":"))])
    (out / "NCD_FULL_METRICS.json").write_text(json.dumps(metrics, indent=2) + "\n")
    fig, ax = plt.subplots(figsize=(12, 4.5))
    for name, (t, e) in plot_data.items():
        ax.plot(t, e, label=name, linewidth=0.8)
    ax.axhline(0.5, color="red", linestyle="--", linewidth=0.8, label="0.5 m event threshold")
    ax.set_xlabel("Time since first scan (s)")
    ax.set_ylabel("Conditional position error (m)")
    ax.set_title("Newer College Short: conditional Base-frame native NDT")
    ax.grid(True, alpha=0.25)
    ax.legend()
    fig.tight_layout()
    fig.savefig(out / "NCD_FULL_ERROR.png", dpi=160)
    plt.close(fig)

    with (out / "NCD_FULL_TRAJECTORY.csv.gz").open("wb") as raw:
        import gzip
        with gzip.GzipFile(fileobj=raw, mode="wb", mtime=0) as gz:
            with __import__("io").TextIOWrapper(gz, encoding="utf-8", newline="") as text:
                source_rows = csv.DictReader(trajectory.open(newline=""))
                writer = csv.DictWriter(text, fieldnames=source_rows.fieldnames, lineterminator="\n")
                writer.writeheader()
                for row in source_rows:
                    if row["source"] in ("NDT", "EKF_CORRECTED"):
                        writer.writerow(row)
    print(json.dumps({"metrics": str(out / "NCD_FULL_METRICS.json"),
                      "paired_NDT": metrics["sources"]["NDT"]["reference_paired_samples"],
                      "paired_EKF_CORRECTED": metrics["sources"]["EKF_CORRECTED"]["reference_paired_samples"],
                      "runtime_hz": metrics["runtime"]["causal_replay_throughput_hz"]}, indent=2))


if __name__ == "__main__":
    main()
