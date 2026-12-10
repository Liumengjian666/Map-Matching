#!/usr/bin/env python3
"""Summarize preregistered full-vs-subset fixed-pose diagnostic probes."""
import argparse
import csv
import math
from pathlib import Path


METHODS = ("M1", "RANDOM", "VOXEL", "STABLE")


def read(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("dataset")
    parser.add_argument("probe_dir", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    stats = read(args.probe_dir / "fixed.csv")
    curves = read(args.probe_dir / "curves.csv")
    curve_map = {}
    for row in curves:
        key = (row["frame"], row["method"], float(row["fraction"]), int(row["seed"]))
        curve_map.setdefault(key, {})[float(row["offset_m"])] = float(row["reward"])
    by_frame = {}
    for row in stats:
        if int(row["seed"]) == 7 and float(row["fraction"]) in (0.5, 1.0):
            by_frame.setdefault(row["frame"], {})[(row["method"], float(row["fraction"]))] = row
    output_rows = []
    for frame, methods in by_frame.items():
        full = methods.get(("FULL", 1.0))
        if full is None:
            raise SystemExit(f"missing full NDT result for {frame}")
        full_pose = [float(value) for value in full["end"].split(";")]
        full_curve = curve_map[(frame, "FULL", 1.0, 7)]
        for method in METHODS:
            row = methods.get((method, 0.5))
            if row is None:
                raise SystemExit(f"missing {method} 50% result for {frame}")
            pose = [float(value) for value in row["end"].split(";")]
            translation_delta = math.sqrt(sum((full_pose[i] - pose[i]) ** 2 for i in (3, 7, 11)))
            curve = curve_map[(frame, method, 0.5, 7)]
            offsets = sorted(set(full_curve) & set(curve))
            errors = [curve[offset] - full_curve[offset] for offset in offsets]
            output_rows.append({
                "dataset": args.dataset, "frame": frame, "method": method,
                "full_points": int(full["n"]), "subset_points": int(row["k"]),
                "terminal_translation_delta_from_full_m": translation_delta,
                "axis_profile_reward_error_RMSE": math.sqrt(sum(value * value for value in errors) / len(errors)),
                "axis_profile_reward_error_max_abs": max(abs(value) for value in errors),
                "gradient_angle_deg": float(row["angle_deg"]),
                "local_step_proxy_error": float(row["step_error"]),
                "selection_ms": float(row["selection_ms"]), "optimizer_ms": float(row["ndt_ms"]),
                "converged": int(row["converged"]), "iterations": int(row["iterations"]),
                "seed_pose_reward_error": float(row["score_error"]),
            })
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(output_rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(output_rows)


if __name__ == "__main__":
    main()
