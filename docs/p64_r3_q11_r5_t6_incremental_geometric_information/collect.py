"""Collect immutable per-frame experiments without filling missing measurements."""
import argparse
import csv
import hashlib
import json
from collections import Counter

import numpy as np
from pathlib import Path
from statistics import median

FRAMES = (1350, 1800, 1980, 2160, 2485, 4215)
HELDOUT = {1800, 1980, 2160, 2485}
TABLES = {
    "loss": "GEOMETRY_INFORMATION_LOSS",
    "source": "SOURCE_RESOLUTION_ABLATION",
    "range": "RANGE_SUPPORT_ABLATION",
    "matched": "MATCHED_PHYSICAL_SUPPORT_RESULTS",
    "increment": "INCREMENTAL_GEOMETRY_INFORMATION",
    "exclusive": "HIGH_RESOLUTION_EXCLUSIVE_SUPPORT",
    "selection": "ADAPTIVE_BUDGET_SELECTION_RESULTS",
    "local": "COMMON_SOLVER_MULTIRESOLUTION_RESULTS",
    "candidate": "CANDIDATE_FAILURE_CLASSIFICATION",
    "runtime": "RUNTIME_BREAKDOWN",
    "curves": "WEAK_DIRECTION_COST_CURVES",
    "strong": "STRONG_ERROR_PROPAGATION",
    "structure_loss": "PHYSICAL_STRUCTURE_LOSS_TRACE",
    "correspondence": "CORRESPONDENCE_MECHANISM_RESULTS",
}


def read(path):
    if path.is_file():
        with path.open(newline="") as stream:
            return list(csv.DictReader(stream))
    return []


def write(path, rows):
    fields = list(dict.fromkeys(k for row in rows for k in row))
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def mean_median(rows, field):
    values = [float(row[field]) for row in rows if row[field] != ""]
    return median(values) if values else None


def empirical_noise(run):
    """Observe common residual covariance and report the assumed scale separately."""
    out = []
    for f in FRAMES:
        beams = run / "final_matched" / str(f) / "physical_beams.npz"
        if not beams.is_file():
            continue
        with np.load(beams) as packet, np.load(run / "scans" / f"scan{f}.npz") as scan:
            data = packet["depth_and_change"].astype(float)
            ids = packet["ids"]
            measured = np.linalg.norm(scan["points"][ids] - scan["origin"][ids], axis=1)
            for j, hypothesis in enumerate(("A", "B")):
                coarse = measured - data[:,j]
                fine = measured - data[:,j+2]
                scales = []
                for k, score in ((0, data[:,5]), (2, data[:,6])):
                    diff = data[:,k+1] - data[:,k]
                    use = (score>1.e-10) & (abs(diff)>1.e-5)
                    scales.append(float(np.median(abs(diff[use])/np.sqrt(2*score[use]))) if use.any() else "")
                c = np.cov(coarse,fine,ddof=0)
                out.append(dict(frame=f, hypothesis=hypothesis, n=len(ids),
                                coarse_assumed_sigma_median_m=scales[0], fine_assumed_sigma_median_m=scales[1],
                                coarse_residual_std_m=np.sqrt(c[0,0]),fine_residual_std_m=np.sqrt(c[1,1]),
                                paired_residual_cov_m2=c[0,1], residual_difference_std_m=np.std(fine-coarse),
                                var_identity_m2=c[0,0]+c[1,1]-2*c[0,1],
                                interpretation="RESIDUAL_ASSOCIATION_AND_POSE_MIXED_NOT_NOISE_CALIBRATION"))
    return out


def adaptive_allocation(run):
    out = []
    for f in FRAMES:
        path = run / "final_matched" / str(f) / "physical_beams.npz"
        if not path.is_file():
            continue
        with np.load(path) as data:
            selected = data["selected"]
            labels = data["group"]
            cells = np.floor(data["source"]/.24).astype(int)
            for kind, keys in (("MAP_GROUP",labels),("SOURCE_24CM",cells)):
                _, groups, counts = np.unique(keys,axis=0,return_counts=True,return_inverse=True)
                kept = np.bincount(groups[selected],minlength=len(counts))
                out.append(dict(frame=f,grouping=kind,cells=len(kept),omitted=int(np.count_nonzero(kept==0)),
                                min_fraction=float(np.min(kept/counts)),max_fraction=float(np.max(kept/counts))))
    return out


def collect(run, out):
    batch = {}
    summaries = {}
    for f in FRAMES:
        folder = run / "final_matched" / str(f)
        summaries[f] = json.loads((folder / "summary.json").read_text())
    for source, dest in TABLES.items():
        rows = []
        for f in FRAMES:
            rows += read(run / "final_matched" / str(f) / (source + ".csv"))
        if source == "runtime":
            for f in FRAMES:
                info = (run / "poses" / f"final{f}.log").read_text().split()
                value = next(token.split("=")[1] for token in info if token.startswith("profiles_s="))
                rows.append(dict(frame=f, stage="NATIVE_ACTUAL_PROFILE_AND_H3", elapsed_s=value))
                pipeline_start = (run / "scans" / f"comp{f}.pcd").stat().st_mtime
                pipeline_end = (run / "final_matched" / str(f) / "summary.json").stat().st_mtime
                rows.append(dict(frame=f, stage="OFFLINE_PIPELINE_WALL_MTIME",
                                 elapsed_s=max(0.,pipeline_end-pipeline_start)))
                for filename, stage in (("matched","SUPPORT_VARIANT_QUERIES"),
                                        ("exclusive","FINE_ONLY_INDEPENDENT_PROBE"),
                                        ("local","COMMON_SOLVER_SWEEP")):
                    source_rows = read(run / "final_matched" / str(f) / (filename + ".csv"))
                    elapsed = sum(float(r["elapsed_s"]) for r in source_rows)
                    rows.append(dict(frame=f, stage=stage, elapsed_s=elapsed))
        batch[source] = rows
        write(out / (dest + ".csv"), rows)

    write(out / "ADAPTIVE_SPATIAL_ALLOCATION.csv", adaptive_allocation(run))
    write(out / "EMPIRICAL_RISK_AND_SHARED_RESIDUAL.csv", empirical_noise(run))
    write(out / "DESKEW_RECEIPT.csv", read(run / "scans" / "DESKEW_RECEIPT.csv"))
    write(out / "NATIVE_CANDIDATE_POSES.csv",
          [row for f in FRAMES for row in read(run / "poses" / f"final{f}.csv")])
    trials = [{
        "scope": "FIXED_FRAME_OPTIMIZER_INITIAL_GUESS",
        "case": row["frame"], "result": row["native_proxy_class"],
        "fine_decision": row["fine_comparison"], "injected_weak_m": row["perturbation_m"],
        "native_selected_remaining_m": row["native_selected_distance_to_unperturbed_m"],
        "reference": "UNPERTURBED_CAUSAL_TRAJECTORY_PROXY",
    } for row in batch["candidate"]]
    misorder = [r for r in trials if r["result"] == "NATIVE_MISORDER_PROXY"]
    selection = [r for r in batch["selection"] if int(r["frame"]) in HELDOUT]
    direct_win = []
    for f in sorted(HELDOUT):
        arms = {r["method"]: r["median_relative_refine_error_m"] for r in selection if int(r["frame"]) == f}
        if not arms or not all(arms.values()):
            continue
        if float(arms["S5"]) < min(float(arms[k]) for k in arms if k != "S5"):
            direct_win.append(f)
    gate_d = bool(any(row["fine_decision"] == "FINE_RESTORES_PROXY" for row in misorder) and len(direct_win) >= 2)
    trials.append({
        "scope": "NEW_ONLINE_CAUSAL_SEQUENCE",
        "case": "T6_GATE_D", "result": "REPLAY_REQUIRED" if gate_d else "NOT_RUN_GATE_C",
        "reference": "UNPERTURBED_CAUSAL_TRAJECTORY_PROXY",
    })
    trials.append({
        "scope": "NORMAL_REPLAY_REGRESSION",
        "case": "T6_GATE_D", "result": "REPLAY_REQUIRED" if gate_d else "NOT_RUN_GATE_C",
        "reference": "T5_FROZEN_NO_T6_ONLINE_CODE",
    })
    write(out / "CONTROLLED_RECOVERY_RESULTS.csv", trials)
    local = [r for r in batch["local"] if int(r["frame"]) in HELDOUT and r["reassociated"] == "1"]
    common = [r for r in batch["increment"] if r["pool"] == "A_SHARED" and r["range"] == "8"]
    runtime = batch["runtime"]
    results = {
        "fusionportable": "20220216_corridor_day",
        "n_heldout": len(HELDOUT),
        "frames": summaries,
        "local_remaining_median_m_heldout": {
            method: {layer: mean_median([r for r in local if r["residual"] == method and r["layer"] == layer],
                                        "remaining_error_m")
                     for layer in ("TARGET", "10CM", "35MM", "RAW")}
            for method in ("POINT_PLANE", "RAY")},
        "adaptive_relative_remaining_median_m_heldout": {
            arm: mean_median([r for r in selection if r["method"] == arm], "median_relative_refine_error_m")
            for arm in sorted({r["method"] for r in selection})},
        "adaptive_best_all_controls_heldout": direct_win,
        "native_proxy_outcomes": dict(Counter(x["result"] for x in trials if x["scope"].startswith("FIXED"))),
        "conditional_I_detail": common,
        "audit_seconds_per_frame": {f: next(float(r["elapsed_s"]) for r in runtime
                                          if int(r["frame"]) == f and r["stage"] == "OFFLINE_PIPELINE_WALL_MTIME") for f in FRAMES},
        "gate_d": gate_d,
        "absolute_fusionportable": "NOT_QUALIFIED",
    }
    (out / "results.json").write_text(json.dumps(results, indent=2, ensure_ascii=False) + "\n")
    # Full real return custody stays in the research workspace. Git publishes visual subsets.
    custody = []

    def receipt(frame, path):
        digest = hashlib.sha256()
        with path.open("rb") as stream:
            for part in iter(lambda: stream.read(1 << 20), b""):
                digest.update(part)
        custody.append(dict(frame=frame, path=path.as_posix(), bytes=path.stat().st_size,
                            sha256=digest.hexdigest()))

    for f in FRAMES:
        for path in (run / "final_matched" / str(f) / "physical_beams.npz",
                     run / "scans" / f"scan{f}.npz"):
            if path.is_file():
                receipt(f, path)
    for name in ("TARGET", "10CM", "35MM", "RAW"):
        receipt("MAP", run / "maps" / (name + ".npy"))
    write(out / "FULL_RESOLUTION_ASSET_RECEIPT.csv", custody)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run", type=Path)
    p.add_argument("out", type=Path)
    a = p.parse_args()
    collect(a.run, a.out)
