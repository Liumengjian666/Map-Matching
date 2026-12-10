#!/usr/bin/env python3
"""Report full late-sequence error and prediction/registration/filter stages."""
import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from evaluate import losses, nearest, read_reference


ARMS = ("A", "M1", "random7", "random19", "random31", "voxel", "RMS")


def read(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def xyz(row, prefix):
    return np.array([float(row[f"{prefix}{i}3"]) for i in range(3)])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path)
    parser.add_argument("reference", type=Path)
    parser.add_argument("run_root", type=Path)
    parser.add_argument("out_dir", type=Path)
    args = parser.parse_args()
    stamps = np.array([int(line.split()[0]) for line in (args.input / "scans.tsv").read_text().splitlines() if line.strip()], dtype=np.int64)
    ref_t, ref_p, _ = read_reference(args.reference, "Boreas")
    ix = nearest(ref_t, stamps)
    paired = np.abs(ref_t[ix] - stamps) == 0
    if not paired.all():
        raise SystemExit("Boreas reference pairing is no longer complete and exact")
    times = (stamps - stamps[0]) / 1e9
    result = {}
    for arm in ARMS:
        rows = read(args.run_root / "baselines" / arm / "trajectory.csv")
        if len(rows) != len(stamps):
            raise SystemExit(f"incomplete Boreas {arm} trajectory")
        stages = {stage: np.array([np.linalg.norm(xyz(row, stage) - ref_p[ix[i]]) for i, row in enumerate(rows)])
                  for stage in ("pred", "ndt", "state")}
        result[arm] = {"rows": rows, "stages": stages}

    out = args.out_dir
    out.mkdir(parents=True, exist_ok=True)
    late = times >= 900.0
    fields = ("frame", "stamp_ns", "time_s", "method", "pred_APE_m", "ndt_APE_m", "state_APE_m",
              "source_points", "supported_points", "support_rate", "actual_points", "iterations",
              "converged", "updates", "native_reward", "selection_ms", "query_ms", "ndt_ms", "correct_ms")
    with (out / "BOREAS_LATE_EVENT_TRACE.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, lineterminator="\n")
        writer.writeheader()
        for arm in ARMS:
            trajectory = result[arm]["rows"]
            sampling = read(args.run_root / "baselines" / arm / "sampling_timing.csv")
            for i in np.flatnonzero(late):
                row, timing = trajectory[i], sampling[i]
                supported = float(row["supported"])
                writer.writerow({
                    "frame": i, "stamp_ns": int(stamps[i]), "time_s": times[i], "method": arm,
                    "pred_APE_m": result[arm]["stages"]["pred"][i],
                    "ndt_APE_m": result[arm]["stages"]["ndt"][i],
                    "state_APE_m": result[arm]["stages"]["state"][i],
                    "source_points": int(row["source"]), "supported_points": int(supported),
                    "support_rate": supported / max(1, float(row["source"])),
                    "actual_points": int(timing["actual_ndt_input"]), "iterations": int(row["iterations"]),
                    "converged": int(row["converged"]), "updates": int(row["updates"]),
                    "native_reward": float(row["native_reward"]),
                    "selection_ms": float(timing["selection_ms"]), "query_ms": float(timing["query_ms"]),
                    "ndt_ms": float(timing["ndt_ms"]), "correct_ms": float(timing["correct_ms"]),
                })

    event_rows = []
    for arm in ARMS:
        err = result[arm]["stages"]["state"]
        for start, end in losses(stamps, err):
            event_rows.append({"method": arm, "start_s": (start-stamps[0])/1e9,
                               "end_s": (end-stamps[0])/1e9, "duration_s": (end-start)/1e9})
    with (out / "BOREAS_SEVERE_EVENTS.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=("method", "start_s", "end_s", "duration_s"), lineterminator="\n")
        writer.writeheader(); writer.writerows(event_rows)

    colors = {"A":"#3949ab", "M1":"#d81b60", "random7":"#00897b", "random19":"#43a047",
              "random31":"#7cb342", "voxel":"#fb8c00", "RMS":"#8e24aa"}
    fig, ax = plt.subplots(figsize=(12, 5))
    for arm in ARMS:
        ax.plot(times, result[arm]["stages"]["state"], label=arm, lw=1.15, color=colors[arm])
    ax.axhline(.5, color="black", ls="--", lw=1, label="0.5 m threshold")
    ax.set(xlabel="Boreas elapsed time (s)", ylabel="Position error (m)", title="Boreas full-sequence final-state error")
    ax.grid(alpha=.25); ax.legend(ncol=4, fontsize=8); fig.tight_layout()
    fig.savefig(out / "Boreas_error_full.png", dpi=180); plt.close(fig)

    stage_arms = ("A", "M1", "random7", "voxel", "RMS")
    fig, axes = plt.subplots(2, 3, figsize=(15, 8), sharex=True, sharey=True)
    for ax, arm in zip(axes.flat, stage_arms):
        for stage, label, style in (("pred", "IMU prediction", "--"), ("ndt", "NDT pose", ":"), ("state", "UKF state", "-")):
            ax.plot(times, result[arm]["stages"][stage], style, lw=1.1, label=label)
        ax.axhline(.5, color="black", ls="--", lw=.8)
        ax.set_title(arm); ax.grid(alpha=.25); ax.set_xlim(895, times[-1])
    axes.flat[-1].axis("off")
    axes[1,0].set_xlabel("Elapsed time (s)"); axes[1,1].set_xlabel("Elapsed time (s)")
    axes[0,0].set_ylabel("Position error (m)"); axes[1,0].set_ylabel("Position error (m)")
    axes[0,0].legend(fontsize=8); fig.suptitle("Prediction, registration and UKF error in the late sequence")
    fig.tight_layout(); fig.savefig(out / "Boreas_late_stage_errors.png", dpi=180); plt.close(fig)


if __name__ == "__main__":
    main()
