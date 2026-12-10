#!/usr/bin/env python3
"""Summarize per-scan M8-R3 runtime by cold, valid, and severe-loss phases."""
import argparse
import csv
from pathlib import Path
import re

import numpy as np

from evaluate import losses, nearest, read_reference


ARMS = ("A", "M1", "random7", "voxel", "random19", "random31", "RMS")
TIMES = ("selection_ms", "query_ms", "ndt_ms", "correct_ms", "core_ms", "e2e_ms")


def read(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def summary(x):
    if not len(x):
        return {key: "" for key in ("mean", "median", "p95", "max")}
    return {"mean": float(np.mean(x)), "median": float(np.median(x)),
            "p95": float(np.percentile(x, 95)), "max": float(np.max(x))}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("dataset", choices=("Boreas", "FusionPortable"))
    parser.add_argument("input", type=Path)
    parser.add_argument("reference", type=Path)
    parser.add_argument("output_root", type=Path)
    parser.add_argument("output_csv", type=Path)
    args = parser.parse_args()

    with (args.input / "scans.tsv").open() as stream:
        stamps = np.array([int(line.split()[0]) for line in stream if line.strip()], dtype=np.int64)
    ref_t, ref_p, _ = read_reference(args.reference, args.dataset)
    ref_i = nearest(ref_t, stamps)
    tolerance = 0 if args.dataset == "Boreas" else 5_000_000
    paired = np.abs(ref_t[ref_i] - stamps) <= tolerance

    output_rows = []
    for method in ARMS:
        arm = args.output_root / "baselines" / method
        trajectories = read(arm / "trajectory.csv")
        sampling = read(arm / "sampling_timing.csv")
        paths = read(arm / "t11_paths.csv")
        if not (len(trajectories) == len(sampling) == len(paths) == len(stamps)):
            raise SystemExit(f"frame count mismatch for {args.dataset}/{method}")
        pose = np.array([[float(row[f"state{i}{j}"]) for i in range(4) for j in range(4)]
                         for row in trajectories]).reshape(-1, 4, 4)
        error = np.full(len(stamps), np.nan)
        error[paired] = np.linalg.norm(pose[paired, :3, 3] - ref_p[ref_i[paired]], axis=1)
        event_mask = np.zeros(len(stamps), dtype=bool)
        event_times = losses(stamps[paired], error[paired])
        paired_indices = np.flatnonzero(paired)
        for start, end in event_times:
            event_mask[paired_indices[(stamps[paired_indices] >= start) & (stamps[paired_indices] <= end)]] = True
        cold = stamps <= stamps[0] + 10_000_000_000
        phase = np.full(len(stamps), "valid_tracking", dtype=object)
        phase[cold] = "cold_first_10s"
        phase[event_mask] = "severe_error_event"
        # Samples without an associated reference remain visible as a separate phase.
        phase[~paired] = "no_reference_pair"
        total = np.array([float(row["total_s"]) * 1000.0 for row in trajectories])
        load = np.array([float(row["load_ms"]) for row in paths])
        timings = {
            "selection_ms": np.array([float(row["selection_ms"]) for row in sampling]),
            "query_ms": np.array([float(row["query_ms"]) for row in sampling]),
            "ndt_ms": np.array([float(row["ndt_ms"]) for row in sampling]),
            "correct_ms": np.array([float(row["correct_ms"]) for row in sampling]),
            "core_ms": total - load,
            "e2e_ms": total,
        }
        point_counts = np.array([float(row["actual_ndt_input"]) for row in sampling])
        available = np.array([float(row["available"]) for row in sampling])
        rss = np.array([float(row["rss_kib"]) for row in paths])
        process_rss = int(re.search(r"Maximum resident set size \(kbytes\): (\d+)",
                                    (Path(str(arm) + ".time.txt")).read_text())[1])
        for phase_name in ("all", "cold_first_10s", "valid_tracking", "severe_error_event", "no_reference_pair"):
            mask = np.ones(len(stamps), dtype=bool) if phase_name == "all" else phase == phase_name
            row = {"dataset": args.dataset, "method": method, "phase": phase_name,
                   "scans": int(mask.sum()), "paired_scans": int((mask & paired).sum()),
                   "mean_points": float(point_counts[mask].mean()) if mask.any() else "",
                   "mean_available_points": float(available[mask].mean()) if mask.any() else "",
                   "peak_frame_RSS_KiB": float(rss[mask].max()) if mask.any() else "",
                   "process_peak_RSS_KiB": process_rss}
            for name in TIMES:
                row.update({f"{name}_{stat}": value for stat, value in summary(timings[name][mask]).items()})
            output_rows.append(row)

    args.output_csv.parent.mkdir(parents=True, exist_ok=True)
    fields = list(output_rows[0])
    with args.output_csv.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, lineterminator="\n")
        writer.writeheader()
        writer.writerows(output_rows)


if __name__ == "__main__":
    main()
