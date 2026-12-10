#!/usr/bin/env python3
"""Compile the frozen R3 sampling arms and inherited IILABS comparison."""
import argparse
import csv
import json
from pathlib import Path

import matplotlib.pyplot as plt


ARMS = ("A", "M1", "random7", "voxel", "random19", "random31", "RMS")
FIELDS = (
    "dataset", "method", "metric_scope", "scans", "reference_pairs",
    "reference_coverage", "ATE_RMSE_m", "ATE_P95_m", "max_m", "RPE_pairs",
    "RPE_1s_m", "position_RPE_1s_m", "RPE_1s_deg", "severe_events",
    "first_severe_s", "severe_duration_s", "map_updates", "mean_points",
    "mean_available_points", "selection_median_ms", "optimization_and_update_median_ms",
    "core_median_ms", "core_P95_ms", "e2e_median_ms", "e2e_P95_ms",
    "e2e_max_ms", "offline_hz", "peak_RSS_KiB", "map_bytes", "source_wait_s",
    "ate_change_vs_A_pct", "rpe_change_vs_A_pct", "core_change_vs_A_pct",
    "points_reduction_vs_A_pct", "same_budget_cost_change_vs_M1_pct",
)


def load_r3(path: Path, dataset: str):
    metrics = path / "metrics" / f"{dataset}_RESULTS.csv"
    with metrics.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    by_method = {row["method"]: row for row in rows}
    if set(ARMS) - set(by_method):
        raise SystemExit(f"{metrics} is missing arms: {sorted(set(ARMS)-set(by_method))}")
    return by_method


def num(row, name):
    value = row.get(name, "")
    return float(value) if value not in (None, "", "None") else None


def normalize(row):
    result = {key: row.get(key, "") for key in FIELDS}
    if not result.get("metric_scope") and row.get("scope"):
        result["metric_scope"] = row["scope"]
    for key in FIELDS[3:]:
        if key in row and row[key] is not None:
            result[key] = row[key]
    return result


def add_changes(rows):
    grouped = {}
    for row in rows:
        grouped.setdefault(row["dataset"], {})[row["method"]] = row
    for dataset, methods in grouped.items():
        baseline = methods["A"]
        m1 = methods["M1"]
        for row in methods.values():
            def pct(field, ref):
                a, b = num(row, field), num(ref, field)
                return 100.0 * (a / b - 1.0) if a is not None and b not in (None, 0) else None
            row["ate_change_vs_A_pct"] = pct("ATE_RMSE_m", baseline)
            row["rpe_change_vs_A_pct"] = pct("RPE_1s_m", baseline)
            row["core_change_vs_A_pct"] = pct("core_median_ms", baseline)
            row["points_reduction_vs_A_pct"] = 100.0 * (1.0 - num(row, "mean_points") / num(baseline, "mean_points"))
            row["same_budget_cost_change_vs_M1_pct"] = pct("core_median_ms", m1)


def read_iilabs(path: Path):
    rows = []
    with path.open(newline="") as stream:
        for row in csv.DictReader(stream):
            if row.get("dataset") != "IILABS":
                continue
            method = row["method"]
            # M8A is the serial M8 runner's full-cloud arm; the older A row
            # used a different build and is not a fair timing denominator.
            if method == "A":
                continue
            if row.get("scans") != "910" or row.get("scope") != "full":
                continue
            method = {
                "M8A": "A",
                "Random7": "random7",
                "Random19": "random19",
                "Random31": "random31",
                "Voxel": "voxel",
            }.get(method, method)
            if method not in ARMS:
                continue
            row["method"] = method
            rows.append(normalize(row))
    return rows


def write_plot(rows, destination: Path):
    names = ("IILABS", "FusionPortable", "Boreas")
    colors = {"A": "#3949ab", "M1": "#d81b60", "random7": "#00897b",
              "random19": "#43a047", "random31": "#7cb342", "voxel": "#fb8c00", "RMS": "#8e24aa"}
    label_offsets = {
        "IILABS": {"random7": (4, 7), "random19": (4, -10), "random31": (4, 14)},
        "FusionPortable": {"random7": (5, 10), "random19": (-48, -11), "random31": (6, 17)},
        "Boreas": {"random7": (5, 10), "random19": (5, -12), "random31": (5, 19)},
    }
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.8))
    for ax, dataset in zip(axes, names):
        selected = [row for row in rows if row["dataset"] == dataset]
        for row in selected:
            x, y = num(row, "core_median_ms"), num(row, "ATE_RMSE_m")
            if x is None or y is None:
                continue
            ax.scatter(x, y, s=52, color=colors.get(row["method"], "#777777"), label=row["method"])
            offset = label_offsets.get(dataset, {}).get(row["method"], (4, 4))
            ax.annotate(row["method"], (x, y), xytext=offset, textcoords="offset points", fontsize=8)
        ax.set_title(dataset)
        ax.set_xlabel("Core median (ms)")
        ax.set_ylabel("ATE RMSE (m)")
        ax.grid(True, alpha=0.25)
    fig.suptitle("M8-R3 sampling: localization error vs core cost (per dataset)")
    fig.tight_layout()
    fig.savefig(destination, dpi=180)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--fp-root", type=Path, required=True)
    parser.add_argument("--boreas-root", type=Path, required=True)
    parser.add_argument("--iilabs-csv", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    output = args.output_dir
    output.mkdir(parents=True, exist_ok=True)
    rows = read_iilabs(args.iilabs_csv)
    for dataset, root in (("FusionPortable", args.fp_root), ("Boreas", args.boreas_root)):
        for method, source in load_r3(root, dataset).items():
            rows.append(normalize(source))
    add_changes(rows)
    with (output / "FULL_SAMPLING_RESULTS.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS, lineterminator="\n")
        writer.writeheader()
        for row in rows:
            writer.writerow({key: "" if row.get(key) is None else row.get(key, "") for key in FIELDS})
    summary = {
        "datasets": sorted({row["dataset"] for row in rows}),
        "rows": rows,
        "scope_note": "IILABS is exposed known-start OptiTrack-conditioned; FusionPortable is map-related conditional reference; Boreas uses shared IMU-referenced positions.",
    }
    (output / "results.json").write_text(json.dumps(summary, indent=2) + "\n")
    write_plot(rows, output / "accuracy_runtime.png")


if __name__ == "__main__":
    main()
