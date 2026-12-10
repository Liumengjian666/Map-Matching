#!/usr/bin/env python3
"""Join preregistered probe frames to full-run support, state, and APE logs."""
import argparse
import csv
from pathlib import Path

import numpy as np

from evaluate import nearest, read_reference


ARMS = ("A", "M1", "random7", "random19", "random31", "voxel", "RMS")


def rows(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def translation(row, prefix):
    return [float(row[f"{prefix}{i}3"]) for i in range(3)]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("dataset", choices=("FusionPortable", "Boreas"))
    parser.add_argument("input", type=Path)
    parser.add_argument("reference", type=Path)
    parser.add_argument("run_root", type=Path)
    parser.add_argument("preregistration", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    prereg = [r for r in rows(args.preregistration) if r["dataset"] == args.dataset]
    ref_t, ref_p, _ = read_reference(args.reference, args.dataset)
    expected = np.array([int(line.split()[0]) for line in (args.input / "scans.tsv").read_text().splitlines() if line.strip()], dtype=np.int64)
    tolerance = 0 if args.dataset == "Boreas" else 5_000_000
    output = []
    for probe in prereg:
        frame = int(probe["frame_index"])
        for arm in ARMS:
            folder = args.run_root / "baselines" / arm
            pose = rows(folder / "trajectory.csv")[frame]
            timing = rows(folder / "sampling_timing.csv")[frame]
            stamp = int(pose["stamp_ns"])
            if stamp != int(expected[frame]) or int(timing["stamp_ns"]) != stamp:
                raise SystemExit(f"frame {frame} timestamp mismatch for {args.dataset}/{arm}")
            ref_index = int(nearest(ref_t, np.array([stamp], dtype=np.int64))[0])
            paired = abs(int(ref_t[ref_index]) - stamp) <= tolerance
            final_t = translation(pose, "state")
            pred_t = translation(pose, "pred")
            ndt_t = translation(pose, "ndt")
            ref_error = float(np.linalg.norm(np.asarray(final_t) - ref_p[ref_index])) if paired else ""
            output.append({
                "dataset": args.dataset, "frame_index": frame,
                "selection_rule": probe["selection_rule"], "method": arm,
                "stamp_ns": stamp, "reference_paired": int(paired), "APE_m": ref_error,
                "available_points": int(timing["available"]), "actual_points": int(timing["actual_ndt_input"]),
                "supported_points": int(pose["supported"]),
                "support_rate_of_source": float(pose["supported"]) / max(1, float(pose["source"])),
                "iterations": int(pose["iterations"]), "converged": int(pose["converged"]),
                "updates": int(pose["updates"]), "native_reward": float(pose["native_reward"]),
                "prediction_xyz": ";".join(f"{x:.9g}" for x in pred_t),
                "ndt_xyz": ";".join(f"{x:.9g}" for x in ndt_t),
                "final_state_xyz": ";".join(f"{x:.9g}" for x in final_t),
                "selection_ms": float(timing["selection_ms"]), "query_ms": float(timing["query_ms"]),
                "ndt_ms": float(timing["ndt_ms"]), "correct_ms": float(timing["correct_ms"]),
            })
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(output[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(output)


if __name__ == "__main__":
    main()
