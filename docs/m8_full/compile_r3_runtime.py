#!/usr/bin/env python3
"""Merge directly measured R3 phase timing and inherited IILABS timing."""
import argparse
import csv
from pathlib import Path


FIELDS = [
    "dataset", "method", "phase", "scans", "paired_scans", "mean_points",
    "selection_ms_mean", "selection_ms_median", "selection_ms_p95", "selection_ms_max",
    "query_ms_mean", "query_ms_median", "query_ms_p95", "query_ms_max",
    "ndt_ms_mean", "ndt_ms_median", "ndt_ms_p95", "ndt_ms_max",
    "correct_ms_mean", "correct_ms_median", "correct_ms_p95", "correct_ms_max",
    "core_ms_mean", "core_ms_median", "core_ms_p95", "core_ms_max",
    "e2e_ms_mean", "e2e_ms_median", "e2e_ms_p95", "e2e_ms_max",
    "offline_hz", "peak_frame_RSS_KiB", "process_peak_RSS_KiB", "source_note",
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--results", type=Path, required=True)
    ap.add_argument("--fp-phases", type=Path, required=True)
    ap.add_argument("--boreas-phases", type=Path, required=True)
    ap.add_argument("--iilabs", type=Path, required=True)
    ap.add_argument("--output", type=Path, required=True)
    args = ap.parse_args()
    out = []
    for path in (args.fp_phases, args.boreas_phases):
        with path.open(newline="") as stream:
            for row in csv.DictReader(stream):
                method_map = {"random7": "random7", "random19": "random19",
                              "random31": "random31", "voxel": "voxel"}
                row["method"] = method_map.get(row["method"], row["method"])
                rec = {f: row.get(f, "") for f in FIELDS}
                rec["source_note"] = "R3 frozen runner; complete phase instrumentation"
                out.append(rec)
    with args.results.open(newline="") as stream:
        summary = list(csv.DictReader(stream))
    for row in summary:
        if row["dataset"] != "IILABS":
            continue
        rec = {f: "" for f in FIELDS}
        mapping = {
            "dataset": "dataset", "method": "method", "scans": "scans",
            "mean_points": "mean_points", "selection_median_ms": "selection_ms_median",
            "core_median_ms": "core_ms_median", "e2e_median_ms": "e2e_ms_median",
            "e2e_P95_ms": "e2e_ms_p95", "e2e_max_ms": "e2e_ms_max",
            "offline_hz": "offline_hz", "peak_RSS_KiB": "peak_frame_RSS_KiB",
        }
        for src, dst in mapping.items():
            if row.get(src) not in (None, ""):
                rec[dst] = row[src]
        rec["phase"] = "all"
        rec["paired_scans"] = row.get("reference_pairs", "")
        rec["peak_frame_RSS_KiB"] = row.get("peak_RSS_KiB", "")
        rec["source_note"] = "Inherited M8-R2 seven-arm summary; per-frame mean/P95 core and stage splits not archived"
        out.append(rec)
    out.sort(key=lambda r: (r["dataset"], r["method"], r["phase"]))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS, lineterminator="\n")
        writer.writeheader()
        writer.writerows(out)


if __name__ == "__main__":
    main()
