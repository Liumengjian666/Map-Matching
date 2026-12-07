#!/usr/bin/env python3
"""Plot whole-sequence baseline diagnostics without fitting the test trajectory."""
import argparse
import csv
from pathlib import Path
import json

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def load_points(path):
    header, payload = path.read_bytes().split(b"DATA binary\n", 1)
    fields = next(line.split()[1:] for line in header.splitlines() if line.startswith(b"FIELDS "))
    return np.frombuffer(payload, "<f4").reshape(-1, len(fields))[:, :3]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("evaluation", type=Path)
    parser.add_argument("map", type=Path)
    parser.add_argument("reference", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    meta = json.loads((args.evaluation / "survey_fit.json").read_text())
    r, t = np.asarray(meta["r_Gs_M"]), np.asarray(meta["t_Gs_M_m"])
    p = load_points(args.map)[::3] @ r.T + t
    reference = np.loadtxt(args.reference)
    with (args.evaluation / "conditional_series.csv").open() as f:
        rows = list(csv.DictReader(f))
    fig, axes = plt.subplots(2, 2, figsize=(13, 8), layout="constrained")
    axes[0, 0].scatter(p[:, 0], p[:, 1], s=0.5, alpha=.16, label="TunnelS prior")
    axes[0, 0].plot(reference[:, 1], reference[:, 2], color="black", lw=1.0, label="TunnelD MS60")
    for method in ("A", "ICP", "GICP", "MRNDT"):
        group = [row for row in rows if row["method"] == method]
        if not group:
            continue
        path = np.array([[float(row["map_x"]), float(row["map_y"]), float(row["map_z"])]
                         for row in group]) @ r.T + t
        axes[0, 0].plot(path[:, 0], path[:, 1], lw=1.0, label=method)
        valid = [row for row in group if row["reference_bracket_valid"] == "1"]
        x = [float(row["time_s"]) for row in valid]
        axes[0, 1].plot(x, [float(row["position_error_m"]) for row in valid], label=method)
        axes[1, 0].plot(x, [float(row["longitudinal_error_m"]) for row in valid], label=method)
        axes[1, 1].plot([float(row["time_s"]) for row in group],
                         [float(row["total_ms"]) for row in group], alpha=.8, label=method)
    axes[0, 0].set(title="Map and estimates in TunnelS survey coordinates", xlabel="X (m)",
                   ylabel="Y (m)", aspect="equal")
    axes[0, 1].set(title="Prism position error | common survey assumed", xlabel="Time (s)", ylabel="m")
    axes[1, 0].set(title="Longitudinal prism error | common survey assumed", xlabel="Time (s)", ylabel="m")
    axes[1, 1].set(title="Core elapsed time", xlabel="Time (s)", ylabel="ms")
    axes[1, 1].axhline(100, color="gray", linestyle=":")
    for ax in axes.flat:
        ax.grid(alpha=.2)
        ax.legend(ncol=2, fontsize=8)
    fig.savefig(args.output, dpi=142)


if __name__ == "__main__":
    main()
