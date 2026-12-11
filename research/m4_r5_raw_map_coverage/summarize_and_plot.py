#!/usr/bin/env python3
"""Freeze-frame tables and figures for M4-R5 raw mapping coverage."""
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
RUN = ROOT / "run"
DOC = ROOT / "docs/m4_r5_raw_map_coverage"
DOC.mkdir(parents=True, exist_ok=True)
FRAMES = [75, 2524, 2548, 2557, 2580, 2605]
FOCUS = [2524, 2548, 2557]
CLASSES = ["Neither", "F-only", "C-only", "Both"]
COLORS = ["#c23b3b", "#4267ac", "#e4932d", "#23946b"]
AXIS = np.array([0.975002, 0.22058, -0.0267369], dtype=np.float64)
AXIS /= np.linalg.norm(AXIS)
SIDE = np.cross(np.array([0.0, 0.0, 1.0]), AXIS)
SIDE /= np.linalg.norm(SIDE)


def main():
    raw = pd.read_csv(RUN / "RAW_MAP_COVERAGE.csv", float_precision="round_trip")
    reason = pd.read_csv(RUN / "reason_probe/pointwise_map_reason.csv")
    trace = pd.read_csv(RUN / "reason_probe/F.csv", float_precision="round_trip")
    frozen = pd.read_csv("/home/jian/m4_exclusive_ws/run/support/F.csv", float_precision="round_trip")
    prior_points = pd.read_csv("/home/jian/m4_exclusive_ws/run/support/support_points.csv", float_precision="round_trip")
    assert len(raw) == 31925 and len(reason) == len(raw)
    joined = raw.merge(reason, on=["frame", "point_index"], suffixes=("", "_replay"), validate="one_to_one")
    assert np.array_equal(joined["class"], joined["class_replay"])
    assert not joined.duplicated(["frame", "point_index"]).any()
    detail_path = DOC / "RAW_MAP_COVERAGE.csv"
    if detail_path.exists():
        prior_detail = pd.read_csv(detail_path, float_precision="round_trip")
        detail_cols = [c for c in prior_detail if c.startswith("raw_support_scan") or c in {
            "raw_support_two_nearest_views_angle_deg", "raw_support_two_nearest_origins_baseline_m"}]
        if detail_cols:
            joined = joined.merge(prior_detail[["frame", "point_index", *detail_cols]],
                                  on=["frame", "point_index"], how="left", validate="one_to_one")

    # Verify the reason-only replay did not alter localization or point selection.
    fields = ["frame", "stamp_ns", "x", "y", "z", "qx", "qy", "qz", "qw", "match_x", "match_y", "match_z",
              "corrections", "input", "selected", "effective", "selected_coarse", "selected_fine", "iter", "converged",
              "leaves_initial", "leaves_final", "association_changes", "supported_endpoint", "selected_xyz_hash", "observation_decision"]
    assert trace[fields].equals(frozen[fields])
    assert np.array_equal(joined["class"], prior_points.set_index(["frame", "point_index"]).loc[
        pd.MultiIndex.from_frame(joined[["frame", "point_index"]]), "class"].to_numpy())

    summaries = []
    loss_rows = []
    for frame, g in joined.groupby("frame", sort=False):
        frame = int(frame)
        for cls, label in enumerate(CLASSES):
            a = g[g["class"] == cls]
            summaries.append({
                "frame": frame, "layer_class": label, "points": int(len(a)),
                "raw_near_010m": int((a.raw_returns_010m > 0).sum()),
                "raw_near_030m": int((a.raw_returns_030m > 0).sum()),
                "raw_two_distinct_scans_030m": int(a.raw_two_scan_support.sum()),
                "raw_nearest_p50_m": float(a.nearest_raw_m.median()) if len(a) else np.nan,
                "raw_nearest_p95_m": float(a.nearest_raw_m.quantile(.95)) if len(a) else np.nan,
                "rep_nearest_p50_m": float(a.rep_nearest_m.median()) if len(a) else np.nan,
                "rep_nearest_p95_m": float(a.rep_nearest_m.quantile(.95)) if len(a) else np.nan,
            })
        n = g[g["class"] == 0]
        loss = {"frame": frame, "neither_points": int(len(n)),
                "raw_near_010m": int((n.raw_returns_010m > 0).sum()),
                "raw_near_030m": int((n.raw_returns_030m > 0).sum()),
                "raw_two_scans_030m": int(n.raw_two_scan_support.sum()),
                "raw_near_but_rep_over_030m": int(((n.raw_returns_030m > 0) & (n.rep_nearest_m > .30)).sum()),
                "raw_near_and_rep_within_030m": int(((n.raw_returns_030m > 0) & (n.rep_nearest_m <= .30)).sum()),
                "raw_nearest_p50_m": float(n.nearest_raw_m.median()),
                "raw_nearest_p95_m": float(n.nearest_raw_m.quantile(.95)),
                "certified_no_raw_030m_by_centroid_bound": int(n.raw_030m_absence_certified_by_15cm_bound.sum()),
                "exact_no_raw_030m": int((n.raw_returns_030m == 0).sum()),
                "no_direct7_leaf": int((n.rejection_stage == "NO_DIRECT7_LEAF").sum()),
                "no_qualifying_plane": int((n.rejection_stage == "NO_QUALIFYING_PLANE").sum()),
                "normal_distance_fail": int((n.rejection_stage == "NORMAL_DISTANCE_FAIL").sum()),
                "finite_footprint_fail": int((n.rejection_stage == "FINITE_FOOTPRINT_FAIL").sum()),
                "raw_near_by_rejection": json.dumps(n[n.raw_returns_030m > 0].groupby("rejection_stage").size().to_dict(), sort_keys=True)}
        loss_rows.append(loss)
    pd.DataFrame(summaries).to_csv(DOC / "RAW_MAP_COVERAGE_BY_LAYER.csv", index=False, float_format="%.9g")
    pd.DataFrame(loss_rows).to_csv(DOC / "COVERAGE_LOSS_ATTRIBUTION.csv", index=False, float_format="%.9g")
    joined.to_csv(DOC / "RAW_MAP_COVERAGE.csv", index=False, float_format="%.9g")

    # Pointwise view: local frozen 15 cm map footprint, actual source points at
    # the causal prediction, layer support class, and raw return within 0.30 m.
    with open("/home/jian/shield1_mechanism_ws/run/fixed/prior_ndt_15cm.pcd", "rb") as f:
        while f.readline().strip() != b"DATA binary":
            pass
        reps = np.frombuffer(f.read(), dtype="<f4").reshape(-1, 3).astype(np.float64)
    fig, axes = plt.subplots(2, 3, figsize=(14, 8.3))
    for ax, frame in zip(axes.flat, FRAMES):
        g = joined[joined.frame == frame]
        tr = trace.loc[trace.frame == frame].iloc[0]
        anchor = np.array([tr.pred_x, tr.pred_y, tr.pred_z])
        rq = (reps - anchor) @ np.array([AXIS, SIDE]).T
        keep = (np.abs(rq[:, 0]) <= 15) & (np.abs(rq[:, 1]) <= 8)
        ax.scatter(rq[keep, 0], rq[keep, 1], s=.35, c="#a6a6a6", alpha=.35, rasterized=True, label="15 cm reps")
        qxy = (g[["x", "y", "z"]].to_numpy() - anchor) @ np.array([AXIS, SIDE]).T
        for code, label, color in zip(range(4), CLASSES, COLORS):
            m = g["class"].to_numpy() == code
            ax.scatter(qxy[m, 0], qxy[m, 1], s=2.5, c=color, alpha=.78, rasterized=True, label=label)
        near = g.raw_returns_030m.to_numpy() > 0
        neither_near = near & (g["class"].to_numpy() == 0)
        ax.scatter(qxy[neither_near, 0], qxy[neither_near, 1], s=18, facecolors="none", edgecolors="#111111", linewidths=.55,
                   label="Neither, raw ≤0.30 m")
        ax.set_title(f"Frame {frame}: {int((g['class']==0).sum())} Neither; {int(near.sum())} raw-near")
        ax.set_xlim(-15, 15); ax.set_ylim(-8, 8); ax.set_aspect("equal")
        ax.set_xlabel("Along outbound map axis (m)"); ax.set_ylabel("Across axis (m)")
        ax.grid(alpha=.15)
    handles, labels = axes.flat[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="lower center", ncol=6, fontsize=8)
    fig.suptitle("Shield1: frozen 15 cm footprint and F-ID points at causal prediction", y=.99)
    fig.tight_layout(rect=(0, .055, 1, .97))
    fig.savefig(DOC / "raw_map_coverage_layers.png", dpi=180)
    plt.close(fig)

    # Mapping start and return views, in the plane of the outbound map axis.
    map_idx = pd.read_csv(RUN / "mapping_scan_index.csv")
    map_xy = (map_idx[["sensor_x", "sensor_y", "sensor_z"]].to_numpy() - np.zeros(3)) @ np.array([AXIS, SIDE]).T
    fs = trace[trace.frame.isin([2524, 2548, 2557, 2580, 2605])].copy()
    pred = fs[["pred_x", "pred_y", "pred_z"]].to_numpy()
    fit = fs[["x", "y", "z"]].to_numpy()
    pred_xy = pred @ np.array([AXIS, SIDE]).T
    fit_xy = fit @ np.array([AXIS, SIDE]).T
    # qx...qw are the F-ID posterior orientation, not the pre-matching
    # prediction. Keep the plot label explicit about this distinction.
    pred_dirs = Rotation.from_quat(fs[["qx", "qy", "qz", "qw"]].to_numpy()).apply(np.tile(np.array([1., 0., 0.]), (len(fs), 1)))
    pred_dir2 = pred_dirs @ np.array([AXIS, SIDE]).T
    map_dirs = map_idx[["view_x", "view_y", "view_z"]].to_numpy() @ np.array([AXIS, SIDE]).T
    fig, ax = plt.subplots(figsize=(10, 7))
    local = (map_xy[:, 0] >= -10) & (map_xy[:, 0] <= 35) & (np.abs(map_xy[:, 1]) <= 12)
    ax.plot(map_xy[:, 0], map_xy[:, 1], color="#6e6e6e", lw=1.2, label="2400 integrated mapping origins")
    stride = 50
    ax.quiver(map_xy[local][::stride, 0], map_xy[local][::stride, 1], map_dirs[local][::stride, 0], map_dirs[local][::stride, 1],
              angles="xy", scale_units="xy", scale=1, width=.003, color="#536b8e", alpha=.75, label="mapping sensor +x")
    ax.scatter(pred_xy[:, 0], pred_xy[:, 1], c="#d0443d", s=40, marker="x", label="return causal prediction")
    ax.scatter(fit_xy[:, 0], fit_xy[:, 1], c="#247a58", s=30, marker="o", facecolors="none", label="return F-ID posterior")
    ax.quiver(pred_xy[:, 0], pred_xy[:, 1], pred_dir2[:, 0], pred_dir2[:, 1], angles="xy", scale_units="xy", scale=1,
              width=.004, color="#cf514a", label="return F-ID posterior +x")
    for (_, row), (x, y) in zip(fs.iterrows(), pred_xy):
        ax.annotate(str(int(row.frame)), (x, y), xytext=(4, 3), textcoords="offset points", fontsize=8)
    ax.set_xlim(-10, 35); ax.set_ylim(-12, 12); ax.set_aspect("equal")
    ax.set_xlabel("Outbound map axis (m)"); ax.set_ylabel("Across axis (m)")
    ax.set_title("Map-start coverage and return scan views (map/test data remain separate)")
    ax.grid(alpha=.2); ax.legend(loc="best", fontsize=8)
    fig.tight_layout()
    fig.savefig(DOC / "mapping_start_return_views.png", dpi=180)
    plt.close(fig)

    # Mutually exclusive point accounting for the three pre-registered focus frames.
    bars = []
    for frame in FOCUS:
        g = joined[(joined.frame == frame) & (joined["class"] == 0)]
        raw_near = g.raw_returns_030m > 0
        bars.append([
            int((~raw_near).sum()),
            int((raw_near & (g.rejection_stage == "NORMAL_DISTANCE_FAIL")).sum()),
            int((raw_near & (g.rejection_stage == "FINITE_FOOTPRINT_FAIL")).sum()),
            int((raw_near & ~g.rejection_stage.isin(["NORMAL_DISTANCE_FAIL", "FINITE_FOOTPRINT_FAIL"])).sum()),
            int((joined[(joined.frame == frame) & (joined["class"] == 1)].shape[0])),
            int((joined[(joined.frame == frame) & (joined["class"] == 2)].shape[0])),
            int((joined[(joined.frame == frame) & (joined["class"] == 3)].shape[0])),
        ])
    labels = ["Neither: no raw ≤0.30 m", "Raw-near, normal gate", "Raw-near, footprint gate", "Raw-near, other",
              "F-only", "C-only", "Both"]
    colors = ["#aeb3b8", "#d0823d", "#7863a9", "#cf514a", "#4267ac", "#e4932d", "#23946b"]
    fig, ax = plt.subplots(figsize=(10, 5.5))
    bottom = np.zeros(len(FOCUS))
    for j, (label, color) in enumerate(zip(labels, colors)):
        vals = np.array([x[j] for x in bars])
        ax.bar([str(x) for x in FOCUS], vals, bottom=bottom, label=label, color=color)
        for i, val in enumerate(vals):
            if val >= 35:
                ax.text(i, bottom[i] + val / 2, str(int(val)), ha="center", va="center", color="white" if j in (1, 2, 4, 5, 6) else "#303030", fontsize=8)
        bottom += vals
    ax.set_ylabel("Unique F-ID source points")
    ax.set_xlabel("Shield1 registered test frame")
    ax.set_title("Coverage loss by stage; raw support is geometric proximity, not correspondence")
    ax.legend(ncol=2, fontsize=8, loc="upper right")
    fig.tight_layout()
    fig.savefig(DOC / "coverage_loss_attribution.png", dpi=180)
    plt.close(fig)

    # Additional concise metadata for the terminal report.
    meta = {"frames": FRAMES, "focus_frames": FOCUS, "same_state_replay_matches_previous_f_trace": True,
            "pointwise_reason_replay_matches_previous_layer_classes": True,
            "reference_counterfactual_allowed_frames": [75, 2524, 2548, 2557],
            "generated_figures": ["raw_map_coverage_layers.png", "mapping_start_return_views.png", "coverage_loss_attribution.png"]}
    (DOC / "analysis_receipt.json").write_text(json.dumps(meta, indent=2) + "\n")
    print(json.dumps(meta, indent=2))


if __name__ == "__main__":
    main()
