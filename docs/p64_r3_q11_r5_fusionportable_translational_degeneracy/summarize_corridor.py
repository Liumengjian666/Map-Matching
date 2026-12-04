"""Summarize completed corridor short runs without fitting a reference transform."""

import argparse
import csv
from itertools import groupby
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation


def rows(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def save(path, records):
    with path.open("w") as f:
        writer = csv.DictWriter(f, list(records[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(records)


def errors(time, positions, orient, ref):
    j = np.searchsorted(ref[:, 0], time).clip(1, len(ref)-1)
    j -= abs(time-ref[j-1, 0]) < abs(time-ref[j, 0])
    ok = abs(time-ref[j, 0]) <= .025
    j = j[ok]
    vec = positions[ok]-ref[j, 1:4]
    e = np.linalg.norm(vec, axis=1)
    ang = np.rad2deg((Rotation.from_quat(ref[j, 4:8]).inv()*orient[ok]).magnitude())
    dt = np.flatnonzero(ok)
    rpe = np.linalg.norm(np.diff(positions[ok], axis=0) - np.diff(ref[j, 1:4], axis=0), axis=1)
    consecutive = np.diff(dt) == 1
    if not len(e):
        raise ValueError("no time-matched poses")
    return dict(matched=len(e), position_rmse_m=np.sqrt(np.mean(e**2)), mean_ate_m=e.mean(),
                p95_m=np.percentile(e, 95), max_m=e.max(), rotation_rmse_deg=np.sqrt(np.mean(ang**2)),
                map_x_rmse_m=np.sqrt(np.mean(vec[:, 0]**2)),
                map_yz_rmse_m=np.sqrt(np.mean(np.sum(vec[:, 1:]**2, axis=1))),
                displacement_delta_approx_0p1s_rmse_m=np.sqrt(np.mean(rpe[consecutive]**2)))


def summarize(root, assets, out):
    out.mkdir(exist_ok=True)
    ref = {name: np.loadtxt(assets / f"{name}_corridor_day.txt") for name in ("official", "paloc")}
    specs = [("N", "A0", root, "ndt"), ("N", "A1", root/"baselines/A1_retry", "ndt"),
             ("N", "A2", root/"pointplane", "icp"), ("N", "A3", root/"baselines/A3_retry", "ndt"),
             ("N", "A4", root/"baselines/A4_retry", "ndt"), ("N", "A5", root/"baselines/A5", "ndt")]
    specs += [(p, arm, root/"baselines"/f"{p}_{mode}", "ndt")
              for p in ("R10", "R5") for arm, mode in (("A0", "A"), ("A4", "R2_NATIVE"))]
    baseline, deviations, runtime, failures = [], [], [], []
    fig, axes = plt.subplots(2, 1, figsize=(10, 8), constrained_layout=True)
    for protocol, arm, folder, kind in specs:
        data = rows(folder/("trajectory.csv" if kind == "ndt" else "icp.csv"))
        assert len(data) == 500, folder
        time = np.array([int(x["stamp_ns"]) for x in data])*1e-9
        if kind == "ndt":
            positions = np.array([[float(x[f"state{i}3"]) for i in range(3)] for x in data])
            orient = Rotation.from_matrix(
                np.array([[float(x[f"state{i}{j}"]) for i in range(3) for j in range(3)] for x in data]).reshape(-1,3,3))
            support = np.array([int(x["supported"]) for x in data])
            update = sum(int(x["updates"]) for x in data)
            seconds = np.array([float(x["total_s"]) for x in data])
            converged = sum(int(x["converged"]) for x in data)
        else:
            positions = np.array([[float(x[k]) for k in ("x", "y", "z")] for x in data])
            orient = Rotation.from_quat([[float(x[k]) for k in ("qx","qy","qz","qw")] for x in data])
            support = np.array([int(x["associations"]) for x in data])
            update, converged = "", ""
            seconds = np.array([float(x["seconds"]) for x in data])
        zero = np.flatnonzero(support==0)
        calls = sum(1 for f in ("r2_events.csv", "interventions.csv") if (folder/f).exists()
                    for _ in rows(folder/f))
        baseline.append(dict(protocol=protocol, arm=arm, frames=len(data), converged=converged,
                             map_updates=update, intervention_or_search_rows=calls,
                             zero_associations=len(zero), status="SHORT_REPLAY_COMPLETED"))
        for name, reference in ref.items():
            deviations.append(dict(protocol=protocol, arm=arm, reference=name,
                                   coordinate_status="AS_PUBLISHED_UNVERIFIED_ORIGIN_NO_ALIGNMENT",
                                   **errors(time, positions, orient, reference)))
        runtime.append(dict(protocol=protocol, arm=arm, mean_s=np.mean(seconds),
                            p95_s=np.percentile(seconds,95), max_s=seconds.max()))
        for _, indexes in groupby(enumerate(zero), lambda q:q[1]-q[0]):
            group=[index for _,index in indexes]
            failures.append(dict(protocol=protocol, arm=arm, start_frame=group[0],
                                 end_frame=group[-1], evidence="ZERO_GEOMETRIC_ASSOCIATIONS"))
        if protocol=="N" and arm in ("A0","A1","A2","A5"):
            axes[0].plot(positions[:,0],positions[:,1],label=arm)
    geom=rows(root/"pointplane/geometry.csv")
    ranges, intervals = [], []
    for protocol in ("N","R10","R5"):
        data=[x for x in geom if x["protocol"]==protocol]
        ids=np.array([int(x["frame"]) for x in data])
        ratio=np.array([float(x["weak_information_ratio"]) for x in data])
        angle=np.array([float(x["angle_to_map_x_deg"]) for x in data])
        low=np.flatnonzero((ratio<.05)&(angle<=15))
        ranges.append(dict(protocol=protocol, evaluated=len(data), weakest_frame=ids[np.argmin(ratio)],
                           minimum_ratio=ratio.min(), median_ratio=np.median(ratio),
                           below_screen_and_x_aligned=len(low)))
        for _, indexes in groupby(enumerate(ids[low]), lambda q:q[1]-5*q[0]):
            group=[index for _,index in indexes]
            if len(group)>=3:
                intervals.append(dict(protocol=protocol,start_frame=group[0],end_frame=group[-1],
                                      sampled_frames=len(group),status="GEOMETRY_SCREEN_PASS"))
        axes[1].plot(ids,ratio,label=protocol)
    save(out/"MATURE_BASELINE_RESULTS.csv",baseline)
    save(out/"AS_PUBLISHED_REFERENCE_RESIDUALS.csv",deviations)
    save(out/"runtime_breakdown.csv",runtime)
    save(out/"FAILURE_TIMELINE.csv",failures or [dict(protocol="ALL",arm="ALL",start_frame="",end_frame="",evidence="NO_ZERO_ASSOCIATION_EVENT")])
    save(out/"RANGE_LIMIT_CONTROL_RESULTS.csv",ranges)
    natural = [x for x in intervals if x["protocol"] == "N"]
    if not natural:
        natural = [dict(protocol="N", start_frame=0, end_frame=499,
                        sampled_frames=ranges[0]["evaluated"], status="NONE_UNDER_PROVISIONAL_SCREEN")]
    save(out/"NATURAL_DEGENERACY_INTERVALS.csv", natural)
    if intervals:
        save(out/"SCREENED_INTERVALS_ALL_PROTOCOLS.csv", intervals)
    axes[0].set(xlabel="Map X (m)",ylabel="Map Y (m)",title="Estimated natural-range trajectories")
    axes[1].axhline(.05,color="gray",linestyle="--")
    axes[1].set(xlabel="Frame",ylabel="Conditioned weak translation information fraction",title="Visible point-to-plane geometry")
    for ax in axes: ax.legend()
    fig.savefig(out/"corridor_short_window.png",dpi=160)


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ("root","assets","output"):
        parser.add_argument(name,type=Path)
    args = parser.parse_args()
    summarize(args.root, args.assets, args.output)
