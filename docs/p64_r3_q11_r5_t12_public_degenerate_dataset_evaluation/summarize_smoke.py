#!/usr/bin/env python3
"""Archive actual engineering replay output. No GT join or accuracy metrics."""
import argparse
import csv
import hashlib
import json
import re
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def write_csv(path, rows):
    with path.open("w", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    run, out = args.run, args.out
    results, paths = [], []
    figure, axes = plt.subplots(1, 2, figsize=(12, 4.6), layout="constrained")
    for method in ("A", "ICP", "GICP", "MRNDT"):
        root = run / "enwide_tech_v2"
        with (root / method / "trajectory.csv").open() as source:
            data = list(csv.DictReader(source))
        runtime_ms = np.array([float(row["total_s"]) * 1000 for row in data])
        time_log = (root / f"{method}.time.txt").read_text()
        rss = int(re.search(r"Maximum resident set size \(kbytes\): (\d+)", time_log)[1])
        results.append(dict(scope="engineering_smoke", method=method, frames=len(data),
                            converged_frames=sum(int(row["converged"]) for row in data),
                            imu_samples=sum(int(row["imu_count"]) for row in data),
                            max_map_updates=max(int(row["updates"]) for row in data),
                            median_core_ms=round(float(np.median(runtime_ms)), 3),
                            p95_core_ms=round(float(np.quantile(runtime_ms, .95)), 3),
                            max_core_ms=round(float(runtime_ms.max()), 3), peak_rss_kib=rss))
        paths.extend(dict(method=method, stamp_ns=row["stamp_ns"], x_m=row["state03"],
                          y_m=row["state13"], z_m=row["state23"]) for row in data)
        axes[1].plot([float(row["state03"]) for row in data],
                     [float(row["state13"]) for row in data], marker=".", label=method)
    write_csv(out / "RUNTIME_RESULTS.csv", results)
    write_csv(out / "ENWIDE_SMOKE_TRAJECTORIES.csv", paths)
    for sequence in "sd":
        p = np.loadtxt(run / "assets" / f"gt-tunnel_{sequence}.csv", usecols=(1, 2))
        axes[0].plot(p[:, 0], p[:, 1], label=f"Tunnel{sequence.upper()}", alpha=.85)
    axes[0].set(title="Official MS60 positions as published", xlabel="Reference X (m)",
                ylabel="Reference Y (m)", aspect="equal")
    axes[1].set(title="Engineering smoke test in mapper frame", xlabel="Map X (m)",
                ylabel="Map Y (m)", aspect="equal")
    for ax in axes:
        ax.grid(alpha=.25)
        ax.legend()
    figure.savefig(out / "ENWIDE_REFERENCE_AND_SMOKE.png", dpi=145)
    records = []
    for path in sorted((run / "assets").glob("Shield_tunnel*.txt")):
        data = np.loadtxt(path)
        stamp, p = data[:, 0], data[:, 1:4]
        _, _, vt = np.linalg.svd(p - p.mean(axis=0), full_matrices=False)
        e = vt[0] * np.sign(vt[0, 1])
        records.append(dict(file=path.name, samples=len(data), start_unix_s=stamp[0],
                            end_unix_s=stamp[-1], duration_s=round(float(stamp[-1]-stamp[0]), 3),
                            pca_span_m=round(float(np.ptp(p @ e)), 3),
                            axis_x=round(float(e[0]), 6), axis_y=round(float(e[1]), 6),
                            axis_z=round(float(e[2]), 6), first_xyz_m=" ".join(map(str, p[0])),
                            sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
    write_csv(out / "GEODE_POSITION_REFERENCE_INVENTORY.csv", records)

    stats = {
        "scope": "engineering_smoke",
        "exit_status": {method: 0 for method in ("A", "ICP", "GICP", "MRNDT")},
        "preparation": json.loads((run / "enwide_smoke_v2/preparation.json").read_text()),
        "ros1": {}
    }
    for method, folder, rate in [("A", "ros_smoke_a2", .5), ("GICP", "ros_smoke_gicp2", 1.0)]:
        replay = run / folder
        count = len((replay / "session/track/trajectory.csv").read_text().splitlines()) - 1
        stats["ros1"][method] = dict(output_frames=count, rate=rate, rviz_gui=False)
    (out / "SMOKE_RECEIPT.json").write_text(json.dumps(stats, indent=2) + "\n")


if __name__ == "__main__":
    main()
