#!/usr/bin/env python3
"""Score predeclared labels offline. Never imported by the localization process."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd


def with_labels(scores, provenance, t12, history):
    gt = np.loadtxt(t12 / "assets/gt-tunnel_d.csv")
    contract = json.loads((t12 / "enwide_contract/survey_fit.json").read_text())
    rotation, translation = np.array(contract["r_Gs_M"]), np.array(contract["t_Gs_M_m"])
    legacy = pd.read_csv(history)
    correct = legacy[(legacy.method == "M0") & (legacy.reference_state == "correct")]
    historical = dict(zip(correct.frame, correct.candidate_id))
    provenance = provenance.set_index(["case", "map", "resolution", "candidate"])
    records = []
    keys = ["case", "map", "resolution", "method"]
    for key, group in scores.groupby(keys, sort=False):
        case, name, res, _ = key
        candidates = group.sort_values(["sum", "candidate"], ascending=[False, True])
        label, kind, distance = "", "UNLABELED", np.nan
        distances = {}
        if case in historical:
            kind, label = "HISTORICAL_DEPTH_REFERENCE", historical[case]
        elif case.startswith("ENWIDE"):
            kind = "CONDITIONAL_TUNNELS_TUNNELD_COMMON_FRAME"
            for p in candidates.itertuples():
                ident = (case, name, res, p.candidate)
                if ident not in provenance.index:
                    continue
                row = provenance.loc[ident]
                stamp = float(row.stamp_ns) * 1e-9
                j = np.searchsorted(gt[:, 0], stamp)
                if j < 1 or j >= len(gt) or gt[j, 0] - gt[j-1, 0] > .15:
                    continue
                xyz = np.array([np.interp(stamp, gt[:, 0], gt[:, k]) for k in (1, 2, 3)])
                pose = row[[f"pose{i}{k}" for i in range(4) for k in range(4)]].astype(float).to_numpy().reshape(4, 4)
                prism = pose[:3, 3] + pose[:3, :3] @ np.array([-.006253, .011775, .10825])
                distances[p.candidate] = np.linalg.norm(rotation @ prism + translation - xyz)
            # Missing full attitude for runtime-only probes excludes the group
            # from correctness claims. Seed/native distance remains diagnostic.
            if distances:
                nearest = min(distances, key=distances.get)
                distance = distances[nearest]
                if len(distances) == len(candidates) and distance <= .35:
                    label = nearest
        covered = bool(label) and label in set(candidates.candidate)
        rank, rank_error, margin = np.nan, np.nan, np.nan
        if covered:
            truth = candidates[candidates.candidate == label].iloc[0]
            wrong = candidates[candidates.candidate != label]
            diff = truth["sum"] - wrong["sum"]
            rank = 1 + int((diff < -1e-9).sum())
            if not wrong.empty:
                margin = float(diff.min())
                rank_error = int(margin > 1e-9)
        first = candidates.iloc[0]
        single = candidates.sort_values(["max_leaf", "candidate"], ascending=[False, True]).iloc[0]
        records.append([*key, len(candidates), kind, covered, label, distance, rank,
                        rank_error, margin, first.candidate, first["sum"], single.candidate,
                        first.mean_leaves, first.hit_fraction])
    return pd.DataFrame(records, columns=[
        *keys, "candidate_count", "reference_contract", "covered", "reference_candidate",
        "min_reference_distance_m", "reference_rank", "unique_top1", "reference_margin",
        "winner", "winner_score", "max_leaf_winner", "winner_mean_leaves", "winner_hit_fraction"])


def summarize_ros(run, out):
    records = []
    for enabled in (0, 1):
        folder = run / f"ros/{enabled}"
        path = folder / "timing.csv"
        if not (folder / "resources.json").is_file() or not path.is_file():
            continue
        data = pd.read_csv(path)
        elapsed = (data.output_mono_ns.iloc[-1]-data.arrival_mono_ns.iloc[0])/1e9
        resources = json.loads((folder / "resources.json").read_text())
        publication = pd.read_csv(folder / "structure_publication.csv")
        pub = publication.serialization_publish_ms.median() if not publication.empty else np.nan
        core = pd.read_csv(folder / "track/trajectory.csv")
        diag = pd.read_csv(folder / "track/m3.csv") if enabled else pd.DataFrame()
        records.append({"m3": enabled, "frames": len(data), "input_hz": 1000/data.sensor_step_ms.median(),
                        "output_hz_wall": len(data)/elapsed,
                        "latency_median_ms": data.latency_ms.median(),
                        "latency_p95_ms": data.latency_ms.quantile(.95),
                        "max_stamp_lag_ms": data.stamp_lag_ms.max(), "queue_max": data.peak_backlog.max(),
                        "native_median_ms": 1000*core.normal_s.median(),
                        "m3_median_ms": diag.total_ms.median() if enabled else np.nan,
                        "m3_p95_ms": diag.total_ms.quantile(.95) if enabled else np.nan,
                        "m3_ndt_queries_median": diag.ndt_queries.median() if enabled else np.nan,
                        "m3_patch_queries_median": diag.structure_queries.median() if enabled else np.nan,
                        "m3_publication_median_ms": pub, **resources})
        if enabled:
            diag.to_csv(out / "CONTINUOUS_STRUCTURE_TRACE.csv", index=False)
            core[["frame", "stamp_ns", "source", "updates", *[f"state{i}{j}" for i in range(4) for j in range(4)]]].to_csv(
                out / "ENWIDE_REPLAY_TRAJECTORY.csv", index=False)
    return pd.DataFrame(records)


def match_replays(run):
    paths = [run / f"ros/{i}/track/trajectory.csv" for i in range(2)]
    if not all(path.is_file() and path.stat().st_size > 0 for path in paths):
        return None
    a, b = [pd.read_csv(path) for path in paths]
    if len(a)!=len(b) or len(a)<329:
        return None
    state = [f"state{i}{j}" for i in range(4) for j in range(4)]
    return {"frames": len(a), "timestamps_equal": a.stamp_ns.equals(b.stamp_ns),
            "input_points_equal": a.source.equals(b.source), "map_updates_equal": a.updates.equals(b.updates),
            "max_abs_pose_matrix_difference": float(np.abs(a[state]-b[state]).to_numpy().max())}


def figures(run, out, scores):
    colors = ["#2c7bb6", "#33a44e", "#a66183"]
    fig, axes = plt.subplots(2, 2, figsize=(12, 8), constrained_layout=True)
    for col, case in enumerate(("ENWIDE221", "ENWIDE244")):
        ax = axes[0,col]
        data = scores[(scores["case"]==case)&(scores.resolution==1.)&(scores["map"]=="annular15")]
        native = data[(data.method=="A_FULL")&(data.candidate=="native")][["x","y","z"]].to_numpy()
        data = data[data.candidate.str.startswith("PHYSICAL")].copy()
        if data.empty:
            ax.text(.5,.5,"No historical physical-axis profile",ha="center",transform=ax.transAxes)
        else:
            data["offset"] = data.candidate.str.rsplit("_", n=1).str[-1].astype(float)
            for method in ["A_FULL","B_VOXEL","C_M1","E_DIFFERENCE","F_M3"]:
                curve = data[data.method==method].sort_values("offset")
                ax.plot(curve.offset,curve["sum"],".-",label=method)
        ax.set_title(case+" | 1 m DIRECT7")
        ax.set_xlabel("Historical offline profile offset (m)")
        ax.set_ylabel("Mean reward")
        ax.legend(fontsize=7)
        metrics = np.load(run / "map_ring/metrics.npy", mmap_mode="r")
        ax = axes[1,col]
        if len(native):
            delta = metrics[:,:3] - native[0]
            nearby = np.linalg.norm(delta, axis=1)<5
            p = metrics[nearby]
            for supported, color, label in [(False,colors[2],"Unconfirmed"),(True,colors[0],"Repeated surface")]:
                q = p[(p[:,-1]>0)==supported]
                ax.scatter(q[:,0],q[:,1],s=3,c=color,alpha=.55,label=label)
            ax.scatter(native[0,0],native[0,1],s=45,c="black",marker="x",label="Native estimate")
        ax.set_aspect("equal")
        ax.set_title("Actual TunnelS mapping returns near candidate")
        ax.set_xlabel("Map x (m)")
        ax.set_ylabel("Map y (m)")
        ax.legend(fontsize=7)
    fig.savefig(out/"ENWIDE_STRUCTURE_AND_PROFILES.png",dpi=145)
    plt.close(fig)
    points = pd.read_csv(run / "fixed/points.csv", usecols=["case","map","resolution","x","y","z","patch","selected"])
    p = points[(points["case"]=="ENWIDE244")&(points["map"]=="annular15")&(points.resolution==1.)]
    fig, axes = plt.subplots(1, 2, figsize=(11, 5),constrained_layout=True)
    for ax, title, gate in zip(axes,("Suggested diagnostic subset","Remaining source cloud"),(1,0)):
        data=p[p.selected==gate]
        for i,label in enumerate(("Repeated base","Stable difference","Unconfirmed")):
            q=data[data.patch==i]
            ax.scatter(q.x,q.y,s=3,c=colors[i],label=f"{label} ({len(q)})")
        ax.set(title=title,xlabel="Sensor x (m)",ylabel="Sensor y (m)",aspect="equal")
        ax.legend(fontsize=7)
    fig.savefig(out/"ENWIDE_SOURCE_CLASSIFICATION.png",dpi=145)
    plt.close(fig)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("workspace",type=Path)
    parser.add_argument("assets",type=Path)
    args=parser.parse_args()
    work,root=args.workspace,args.assets
    run=work/"run"
    out=Path(__file__).resolve().parent
    t12=root/"p64_r3_q11_r5_t12_ws/run"
    history=root/"p64_r3_q2_ws/docs/p64_r3_q2_multi_hypothesis_geometry/full_candidate_ranking.csv"
    score=pd.read_csv(run/"fixed/scores.csv")
    provenance=pd.read_csv(run/"fixtures/candidate_provenance.csv",dtype={"stamp_ns":str})
    rank=with_labels(score,provenance,t12,history)
    rank.to_csv(out/"MULTI_CANDIDATE_DISCRIMINATION_RESULTS.csv", index=False)
    profiles=score.merge(rank[["case","map","resolution","method","reference_contract","covered","reference_candidate"]],
                         on=["case","map","resolution","method"])
    profiles.to_csv(out/"CANDIDATE_OBJECTIVE_CURVES.csv.gz",index=False,compression={"method":"gzip","mtime":0})
    pd.read_csv(run/"fixed/pairs.csv").to_csv(out/"PAIRWISE_CANDIDATE_RESULTS.csv.gz",index=False,
                                             compression={"method":"gzip","mtime":0})
    quality = pd.read_csv(run/"fixed/quality.csv")
    quality.to_csv(out/"WEAK_SUBSPACE_CONTRIBUTION_RESULTS.csv",index=False)
    rank[rank["case"].str.match(r"ENWIDE|FUSION")].merge(
        quality[["case","map","resolution","method","joint_dim","weak_normalized","strong_min_normalized"]],
        on=["case","map","resolution","method"]).to_csv(out/"MULTI_RESOLUTION_STRUCTURE_RESULTS.csv",index=False)
    timed=pd.read_csv(run/"fixed/time.csv")
    timed.insert(0,"scope","FIXED_FRAME_ALL_CONTROLS")
    ros=summarize_ros(run,out)
    if not ros.empty:
        ros.insert(0,"scope","ROS1_ORIGINAL_RATE")
    pd.concat([timed,ros],ignore_index=True).to_csv(out/"RUNTIME_RESULTS.csv",index=False)
    fields=["case","map","resolution","method","n","base","micro","unknown","strong_min_normalized"]
    quality[fields].to_csv(out/"STRUCTURE_SELECTION_RESULTS.csv",index=False)
    pd.read_csv(run/"fixed/raw_support.csv").to_csv(out/"RAW_SOURCE_PREPROCESSING_RESULTS.csv",index=False)
    repeat = []
    for mode in ("map","map_ring"):
        meta=json.loads((run/f"{mode}.log").read_text())
        metrics=np.load(run/mode/"metrics.npy",mmap_mode="r")
        good=metrics[metrics[:,-1]>0]
        amp=np.minimum(np.abs(good[:,9]),np.abs(good[:,10]))
        meta.update({"mode":mode,"support_fraction":len(good)/len(metrics),
                     "median_cross_group_distance_m":np.median(good[:,3]),
                     "median_local_rms_a_m":np.median(good[:,6]),
                     "median_local_rms_b_m":np.median(good[:,7]),
                     "median_background_rms_m":np.median(good[:,8]),
                     "median_normal_angle_deg":np.degrees(np.arccos(np.clip(np.median(good[:,5]),-1.,1.))),
                     "p95_joint_offset_m":np.quantile(amp,.95),
                     "p99_joint_offset_m":np.quantile(amp,.99)})
        repeat.append(meta)
    pd.DataFrame(repeat).to_csv(out/"STRUCTURAL_REPEATABILITY_RESULTS.csv",index=False)
    pd.read_csv(run/"map/groups.csv").to_csv(out/"MAPPING_GROUP_MANIFEST.csv",index=False)
    native=rank[(rank.method=="A_FULL") & (rank.resolution==1.) & rank["map"].isin(("annular15","legacy"))]
    summary={"fixed_frame_count":int(rank["case"].nunique()),"fixed_contexts":int(len(rank)/6),
             "candidate_rows":int(len(score)), "repeatability":repeat,"read_only_equivalence":match_replays(run),
             "candidate_denominators":[{"contract":k,"contexts":len(v),"covered":int(v.covered.sum()),
                                         "native_misrank":int((v.covered & (v["unique_top1"]==0)).sum())}
                                        for k,v in native.groupby("reference_contract")]}
    for name, ref in (("ENWIDE_conditional", "CONDITIONAL_TUNNELS_TUNNELD_COMMON_FRAME"),
                      ("historical_depth", "HISTORICAL_DEPTH_REFERENCE")):
        failed = native[native.covered & (native.reference_contract==ref) & (native.unique_top1==0)]
        selected = rank[(rank.method=="F_M3")&(rank.resolution==1.)].merge(failed[["case","map"]],on=["case","map"])
        summary[name]={"native_misranks":len(failed),"corrected_top1":int((selected.unique_top1==1).sum())}
    summary["gates"]={"A":"PASS","B":"PASS","C":"PASS","D":"PASS",
                      "E":"FAIL","F":"FAIL","G":"PASS",
                      "stable_micro_certificate":"FAIL","independent_ENWIDE_truth":"BLOCKED",
                      "FusionPortable_station_repeatability":"BLOCKED","realtime_10_hz":"FAIL","M4_ready":"FAIL"}
    (out/"results.json").write_text(json.dumps(summary,indent=2)+"\n")
    figures(run,out,score)
    print(json.dumps(summary,indent=2))


if __name__=="__main__":
    main()
