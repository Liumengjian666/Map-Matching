#!/usr/bin/env python3
"""Plot the preselected TunnelD natural-difficulty replay window."""
import argparse
import csv
import gzip
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("artifacts", type=Path)
    args = parser.parse_args()
    d = args.artifacts
    with gzip.open(d / "FULL_TRAJECTORIES_AND_SUPPORT.csv.gz", "rt") as f:
        rows = list(csv.DictReader(f))
    fig, axes = plt.subplots(2, 1, sharex=True, figsize=(10, 6), layout="constrained")
    for method in ("A", "D0", "E0", "T10"):
        scope = "survey_aided" if method == "A" else "recovery_prefix"
        group = [r for r in rows if r["scope"] == scope and r["method"] == method and
                 float(r["time_s"]) <= 33 and r["longitudinal_error_m"]]
        axes[0].plot([float(r["time_s"]) for r in group],
                     [float(r["longitudinal_error_m"]) for r in group],
                     label=method, linestyle={"A": "-", "D0": "-", "E0": ":", "T10": "--"}[method])
    with (d / "CANDIDATE_FAILURE_ANALYSIS.csv").open() as f:
        events = list(csv.DictReader(f))
    for y, method in enumerate(("T10", "E0", "D0")):
        group = [x for x in events if x["method"] == method and x["trigger"] == "1"]
        axes[1].scatter([float(x["time_s"]) for x in group], [y] * len(group),
                        s=10, label=method)
    axes[0].axhline(0, color="gray", lw=.5)
    axes[0].set(ylabel="Longitudinal prism error (m)",
                title="Conditional position comparison | same survey origin assumed")
    axes[0].legend()
    axes[1].set(yticks=range(3), yticklabels=["T10", "E0", "D0"], xlabel="Sensor time (s)",
                title="Actual search activations | no state injection")
    for ax in axes:
        ax.grid(alpha=.2)
    fig.savefig(d / "ENWIDE_RECOVERY_DIAGNOSTIC.png", dpi=145)


if __name__ == "__main__":
    main()
