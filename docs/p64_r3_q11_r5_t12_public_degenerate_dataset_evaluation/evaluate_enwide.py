#!/usr/bin/env python3
"""Evaluate positions with a mapping-only transform and explicit survey assumptions."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def matched(query_time, reference, max_bracket):
    i = np.clip(np.searchsorted(reference[:, 0], query_time), 1, len(reference) - 1)
    pre, post = reference[i - 1, 0], reference[i, 0]
    keep = (pre <= query_time) & (query_time <= post) & (post - pre <= max_bracket)
    alpha = ((query_time - pre) / (post - pre))[:, None]
    position = reference[i - 1, 1:4] + alpha * (reference[i, 1:4] - reference[i - 1, 1:4])
    return keep, position


def fit_rigid(x, y):
    xc, yc = x.mean(0), y.mean(0)
    u, singular, vt = np.linalg.svd((x - xc).T @ (y - yc))
    sign = np.linalg.det(vt.T @ u.T)
    r = vt.T @ np.diag([1., 1., sign]) @ u.T
    t = yc - xc @ r.T
    return r, t, singular


def summarize(a):
    a = np.asarray(a)
    if not len(a):
        return {}
    return {"rmse": np.sqrt(np.mean(a ** 2)), "median": np.median(a),
            "p95": np.quantile(a, .95), "max": a.max()}


def survey_contract(odom, reference, rule, lever):
    import rosbag
    raw = []
    with rosbag.Bag(str(odom)) as bag:
        for _, msg, _ in bag.read_messages(topics=["/Odometry"]):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            raw.append([msg.header.stamp.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w])
    values = np.asarray(raw)
    t = values[:, 0]
    p = values[:, 1:4] + Rotation.from_quat(values[:, 4:]).apply(lever)
    valid, gt = matched(t, reference, rule["reference_max_interpolation_bracket_s"])
    keep = (np.floor((t - t[0]) / 12).astype(int) % 2) == 0
    train, holdout = valid & keep, valid & ~keep
    if train.sum() < 3 or holdout.sum() < 3:
        raise ValueError("missing model-fit or withheld reference poses")
    r, offset, singular = fit_rigid(p[train], gt[train])
    _, _, vt = np.linalg.svd(gt[train] - gt[train].mean(0), full_matrices=False)
    axis = vt[0]
    if axis @ (gt[train][np.argmin(gt[train][:, 0])] - gt[train][0]) < 0:
        axis = -axis
    error = p @ r.T + offset - gt
    ref_span = np.ptp(gt[valid] @ axis)
    map_span = np.ptp((p[valid] @ r.T) @ axis)
    result = {"fit_poses": int(train.sum()), "withheld_poses": int(holdout.sum()),
              "mapping_poses": len(p), "r_Gs_M": r.tolist(), "t_Gs_M_m": offset.tolist(),
              "rigid_fit_cross_cov_singular_values": singular.tolist(),
              "axis_Gs": axis.tolist(), "map_prism_axial_span_m": map_span,
              "survey_axial_span_m": ref_span, "span_error_m": map_span - ref_span,
              "fit_position_m": summarize(np.linalg.norm(error[train], axis=1)),
              "heldout_position_m": summarize(np.linalg.norm(error[holdout], axis=1)),
              "heldout_longitudinal_m": summarize(np.abs(error[holdout] @ axis)),
              "scope": "fit uses mapping-run reference only"}
    return result, r, offset, axis


def span_events(t, flagged, duration):
    indices = np.flatnonzero(flagged)
    groups = np.split(indices, np.flatnonzero(np.diff(indices) != 1) + 1)
    return [{"start_s": float(t[g[0]] - t[0]), "end_s": float(t[g[-1]] - t[0]),
             "duration_s": float(t[g[-1]] - t[g[0]]), "frames": len(g)}
            for g in groups if len(g) and t[g[-1]] - t[g[0]] >= duration]


def compare(run, ref, r, offset, axis, lever, rule):
    with (run / "trajectory.csv").open() as f:
        rows = list(csv.DictReader(f))
    with (run / "diagnostics.csv").open() as f:
        diagnostics = list(csv.DictReader(f))
    if len(rows) != len(diagnostics) or not rows:
        raise ValueError(f"unpaired summaries in {run}")
    t = np.array([int(row["stamp_ns"]) for row in rows]) / 1e9
    lidar = np.array([[float(row[f"state{i}{j}"]) for i in range(3) for j in range(4)]
                      for row in rows]).reshape(-1, 3, 4)
    p = (lidar[:, :, 3] + lidar[:, :, :3] @ lever) @ r.T + offset
    valid, gt = matched(t, ref, rule["reference_max_interpolation_bracket_s"])
    error = p - gt
    longitudinal = error @ axis
    transverse = np.linalg.norm(error - longitudinal[:, None] * axis, axis=1)
    angles, ratios = np.full(len(t), np.nan), np.full(len(t), np.nan)
    for i, row in enumerate(diagnostics):
        h = -np.fromstring(row["native_hessian"], sep=";").reshape(6, 6)
        h = (h + h.T) * .5
        if np.linalg.eigvalsh(h[3:, 3:])[0] <= 0:
            continue
        s = h[:3, :3] - h[:3, 3:] @ np.linalg.solve(h[3:, 3:], h[3:, :3])
        values, vectors = np.linalg.eigh(s)
        if values[0] < -1e-8 * np.linalg.norm(values) or values.sum() <= 0:
            continue
        ratios[i] = max(0.0, values[0] / values.sum())
        angles[i] = np.degrees(np.arccos(np.clip(abs(axis @ r @ vectors[:, 0]), 0.0, 1.0)))
    lag = np.searchsorted(t, t + rule["rpe_lag_s"])
    lag = np.minimum(lag, len(t) - 1)
    near = np.maximum(np.arange(len(t)), lag - 1)
    lag = np.where(np.abs(t[near] - t - 1) < np.abs(t[lag] - t - 1), near, lag)
    pairs = valid & valid[lag] & (np.abs(t[lag] - t - 1) <= rule["rpe_scan_max_difference_s"])
    limit = rule["natural_event_threshold"]
    events = span_events(t, valid & (angles <= limit["weak_axis_max_angle_deg"]) &
                         (np.abs(longitudinal) > limit["longitudinal_m"]), limit["duration_s"])
    series = [dict(method=run.name, time_s=t[i] - t[0], stamp_ns=int(rows[i]["stamp_ns"]),
                   map_x=lidar[i, 0, 3], map_y=lidar[i, 1, 3], map_z=lidar[i, 2, 3],
                   reference_bracket_valid=int(valid[i]), position_error_m=np.linalg.norm(error[i]) if valid[i] else "",
                   longitudinal_error_m=longitudinal[i] if valid[i] else "",
                   transverse_error_m=transverse[i] if valid[i] else "",
                   native_schur_ratio=ratios[i], axis_angle_deg=angles[i],
                   native_support=rows[i]["supported"], native_reward=rows[i]["native_reward"],
                   updates=rows[i]["updates"], total_ms=float(rows[i]["total_s"]) * 1000)
              for i in range(len(t))]
    metrics = {"output_frames": len(t), "expected_input_frames": 1189, "position_reference_pairs": int(valid.sum()),
               "rpe_pairs": int(pairs.sum()), "position_m_conditional": summarize(np.linalg.norm(error[valid], axis=1)),
               "axis_error_m_conditional": summarize(np.abs(longitudinal[valid])),
               "transverse_error_m_conditional": summarize(transverse[valid]),
               "rpe_1s_m": summarize(np.linalg.norm((error[lag] - error)[pairs], axis=1)),
               "core_ms": summarize([x["total_ms"] for x in series]),
               "axis_angle_valid_frames": int(np.isfinite(angles).sum()),
               "potential_events_conditional": events}
    return metrics, series


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mapping_odom", type=Path)
    parser.add_argument("assets", type=Path)
    parser.add_argument("runs", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    protocol = json.loads(Path(__file__).with_name("full_protocol.json").read_text())
    lever = np.array([-.006253, .011775, .10825])
    train = np.loadtxt(args.assets / "gt-tunnel_s.csv")
    test = np.loadtxt(args.assets / "gt-tunnel_d.csv")
    args.output.mkdir(exist_ok=True)
    survey, r, shift, axis = survey_contract(args.mapping_odom, train, protocol, lever)
    (args.output / "survey_fit.json").write_text(json.dumps(survey, indent=2) + "\n")
    results, output = {}, []
    for name in protocol["methods"]:
        if (args.runs / name / "trajectory.csv").exists():
            results[name], rows = compare(args.runs / name, test, r, shift, axis, lever, protocol)
            output.extend(rows)
    if output:
        with (args.output / "conditional_series.csv").open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(output[0]), lineterminator="\n")
            writer.writeheader()
            writer.writerows(output)
        (args.output / "conditional_baselines.json").write_text(json.dumps(results, indent=2) + "\n")
    print(json.dumps(survey, indent=2), flush=True)


if __name__ == "__main__":
    main()
