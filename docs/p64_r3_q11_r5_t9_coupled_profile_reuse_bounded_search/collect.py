"""Summarize completed T9 runs and preserve the signed, sampled observations."""
from collections import defaultdict
import csv
import json
from pathlib import Path
import re
import statistics
import sys

import numpy as np

root, out = map(Path, sys.argv[1:3])


def read(path):
    if not path.exists():
        return []
    with path.open() as file:
        return list(csv.DictReader(file))


def table(name, fields, data):
    with (out / (name + ".csv")).open("w") as file:
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(fields.split(","))
        writer.writerows(data)


def values(xs):
    if not xs:
        return [""] * 3
    return [statistics.median(xs), float(np.percentile(xs, 95)), max(xs)]


def finished(path):
    return path.with_suffix(path.suffix + ".time.txt").exists() and (
        "Exit status: 0" in path.with_suffix(path.suffix + ".time.txt").read_text()
    )


equivalence, profiles, bounds, fallback_rows = [], [], [], []
for log in sorted(root.rglob("*.stderr.log")):
    run = str(log.relative_to(root))[:-len(".stderr.log")]
    for line in log.read_text(errors="replace").splitlines():
        if line.startswith("T9_SCORE,"):
            index, source, native, scalar, native_s, scalar_s = line.split(",")[1:]
            equivalence.append([run, index, source, float(native), float(scalar),
                                abs(float(native)-float(scalar)), float(native_s)*1000, float(scalar_s)*1000])
        elif line.startswith("T9_PROFILE,"):
            profiles.append([run, *line.split(",")[1:]])
        elif line.startswith("T9_BOUND,"):
            bounds.append([run, *line.split(",")[1:]])
        elif line.startswith("T9_FALLBACK,"):
            fallback_rows.append([run, *line.split(",")[1:]])

table("NUMERICAL_EQUIVALENCE", "run,index,kind,native_cost,scalar_cost,abs_error,native_ms,scalar_ms", equivalence)
table("PROFILE_REUSE_RESULTS", "run,arm,slot_m,cross_block_norm,rebuild,active_bound,prediction_gap_scaled,changed_source_points,predicted_cost_gap,returned_gap_scaled", profiles)
table("BOUND_VALIDATION_RESULTS", "run,arm,slot_m,coarse_cost,reference_reward,upper_reward,proposed_prune,is_sampled_winner,cumulative_s", bounds)

table("FALLBACK_RESULTS", "run,first_guard,full_bank_guard", fallback_rows)

active, runtime, recalls, trajectories, ablation, submitted, bank_rows, rpe_rows = ([] for _ in range(8))
published = {}
event_logs = sorted(root.rglob("t5_events.csv"))
control_paths = {}
for log in event_logs:
    path = log.parent
    if path.name == "0" and finished(path):
        control_paths[path.parent.parent.name, path.parent.name] = path
for event_log in event_logs:
    path = event_log.parent
    if not finished(path) or path.parent.parent.name not in {"development", "transfer", "normal"}:
        continue
    delta, arm, region = path.name, path.parent.name, path.parent.parent.name
    events = {int(r["frame"]):r for r in read(event_log)}
    scans = read(path / "trajectory.csv")
    control_path = path.parent / "0"
    if not finished(control_path):
        control_path = control_paths.get((region, arm), control_path)
    control = {int(r["frame"]):r for r in read(control_path / "trajectory.csv")}
    warm = 0 if region == "normal" else 12
    stage = defaultdict(list)
    for r in read(path / "t8_profile.csv"):
        if int(r["frame"]) < warm:
            continue
        stage[r["stage"],r["metric"]].append(float(r["value"])/(1e6 if r["unit"]=="ns" else 1))
    for (phase, metric), counts in sorted(stage.items()):
        runtime.append([region, arm, delta, phase, metric, len(counts), *values(counts)])
    elapsed, detect, recovery, error, strong, ape, rpe = ([] for _ in range(7))
    comparison = []
    switches, admitted, first_latency = 0, 0, ""
    for r in scans:
        i = int(r["frame"])
        if i < warm:
            continue
        elapsed.append(float(r["total_s"])*1000)
        state = [float(r["state03"]), float(r["state13"]), float(r["state23"])]
        matrix = [float(r[f"state{a}{b}"]) for a in range(4) for b in range(4)]
        trajectories.append([region,arm,delta,i,r["stamp_ns"],*state,r["updates"],*matrix])
        if i in control:
            error.append(state[0]-float(control[i]["state03"]))
            strong.append(np.linalg.norm(np.array(state[1:])-[float(control[i]["state13"]),float(control[i]["state23"])]))
            other = np.array([float(control[i][f"state{a}{b}"]) for a in range(4) for b in range(4)]).reshape(4,4)
            pose=np.array(matrix).reshape(4,4)
            comparison.append((int(r["stamp_ns"]),pose,other))
            ape.append(np.linalg.norm(pose[:3,3]-other[:3,3]))
        e = events.get(i)
        if not e:
            continue
        detect.append(float(e["det_s"])*1000)
        submitted.append([region,arm,delta,i,e["trigger"],e["accepted"],e["submitted_switch"],e["status"],e["final_check"],e["submitted_pose"]])
        if e["trigger"]!="1":
            continue
        switches += int(e["submitted_switch"])
        admitted += int(e["accepted"])
        stages = ("det_s","coarse_s","bank_s","geom_s","fine_s","guard_s")
        recovery.append(sum(float(e[key])*1000 for key in stages))
        if first_latency=="" and e["submitted_switch"]=="1":
            first_latency=elapsed[-1]
    recovery_frame=next((j+1 for j in range(len(error)-2) if all(abs(e)<=.1 for e in error[j:j+3])), "")
    rms = np.sqrt(np.mean(np.square(error))) if error else ""
    rss = re.search(r"Maximum resident set size \(kbytes\): (\d+)",Path(str(path)+".time.txt").read_text())
    active.append([region,arm,delta,len(elapsed),len(recovery),admitted,switches,
                   error[-1] if error else "",rms,max(map(abs,error)) if error else "",
                   max(strong) if strong else "",recovery_frame,first_latency,*values(recovery),*values(elapsed),
                   values(detect)[0],rss.group(1) if rss else "",float(np.sqrt(np.mean(np.square(ape)))) if ape else "",
                   float(np.percentile(ape,95)) if ape else "", float(np.percentile(np.abs(error),95)) if error else ""])
    for j,(stamp,cur,ref) in enumerate(comparison):
        candidates = [(abs(end-stamp-10**9),next_cur,next_ref) for end,next_cur,next_ref in comparison[j+1:]
                      if abs(end-stamp-10**9)<=50_000_000]
        if not candidates:
            continue
        _,next_cur,next_ref = min(candidates,key=lambda candidate:candidate[0])
        relative = np.linalg.solve(np.linalg.solve(ref,next_ref),np.linalg.solve(cur,next_cur))
        rpe.append((np.linalg.norm(relative[:3,3]),np.degrees(np.arccos(np.clip((np.trace(relative[:3,:3])-1)/2,-1,1)))))
    rpe_rows.append([region,arm,delta,len(rpe),*values([q[0] for q in rpe]),*values([q[1] for q in rpe])])
    published[f"{region}/{arm}/{delta}"]={"scans":len(elapsed),"recovery_ms":values(recovery)[0],
                                         "weak_rms_m":float(rms) if rms!="" else "",
                                         "final_weak_m":error[-1] if error else "",
                                         "recovery_frame":recovery_frame}
    bank = defaultdict(list)
    for candidate in read(path/"t5_bank.csv"):
        bank_rows.append([region,arm,delta,candidate["frame"],candidate["kind"],candidate["index"],candidate["u_m"],candidate["native_cost"],candidate["kkt"],candidate["pose"]])
        if candidate["kind"]=="MODE":
            bank[int(candidate["frame"])].append(candidate)
    for frame, candidates in sorted(bank.items()):
        if frame not in control:
            continue
        proxy = float(control[frame]["state03"])
        scores = sorted(candidates,key=lambda item:float(item["native_cost"]))
        errors = [abs(float(item["pose"].split(";")[3])-proxy) for item in scores]
        recalls.append([region,arm,delta,frame,len(errors),min(errors),errors[0],
                        next((rank for rank,value in enumerate(errors,1) if value<=.10),""),
                        events[frame]["submitted_switch"]])
    for phase, metric in [("candidate_bank","profiles"),("candidate_bank","ndt_queries"),
                          ("candidate_bank","wall"),("point_plane_refinement","fine_queries"),("strong_guard","ndt_queries")]:
        data = stage.get((phase,metric),[])
        if data:
            ablation.append([region,arm,delta,phase,metric,len(data),*values(data)])

table("ACTIVE_LOCALIZATION_RESULTS","region,arm,delta_m,scans,triggers,admissions,switches,final_weak_m,weak_rms_m,max_weak_m,max_strong_m,recovery_frame,first_switch_scan_ms,recovery_median_ms,recovery_p95_ms,recovery_max_ms,scan_median_ms,scan_p95_ms,scan_max_ms,detect_median_ms,peak_rss_kib,proxy_ape_rmse_m,proxy_ape_p95_m,weak_abs_p95_m",active)
table("RUNTIME_BREAKDOWN","region,arm,delta_m,stage,metric,observations,median,p95,max",runtime)
table("CANDIDATE_RECALL_RESULTS","region,arm,delta_m,frame,modes,best_weak_proxy_error_m,top1_weak_proxy_error_m,first_rank_within_100mm,submitted_switch",recalls)
table("CAUSAL_TRAJECTORIES","region,arm,delta_m,frame,stamp_ns,x,y,z,updates,"+",".join(f"state{a}{b}" for a in range(4) for b in range(4)),trajectories)
table("SUBMITTED_POSES","region,arm,delta_m,frame,trigger,accepted,switch,status,final_check,pose",submitted)
table("CANDIDATE_BANK","region,arm,delta_m,frame,kind,index,u_m,native_cost,kkt,pose",bank_rows)
table("PROXY_RPE","region,arm,delta_m,pairs,translation_median_m,translation_p95_m,translation_max_m,rotation_median_deg,rotation_p95_deg,rotation_max_deg",rpe_rows)
table("ABLATION_RESULTS","region,arm,delta_m,stage,metric,observations,median,p95,max",ablation)
(out/"results.json").write_text(json.dumps({"base":"57b8a5a5fb23a43b6ef4f84b01436789b072af98",
    "score_samples": len(equivalence), "max_score_error":max((r[5] for r in equivalence),default=None),
    "profile_trials":len(profiles),"bound_probes":len(bounds),"fallbacks":len(fallback_rows),
    "gates":{"A":"PASS","B":"PASS","C":"FAIL","D":"FAIL","E":"FAIL","F":"BLOCKED"},
    "comparison_reference":"same-arm unperturbed causal trajectory",
    "ros1_real_replay_scans":24,"passed_joint_candidate":None,"runs":published},indent=2)+"\n")
