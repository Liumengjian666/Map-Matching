"""Collect measured T5 results and distinguish relative recovery from map accuracy."""
import argparse
from collections import defaultdict
import csv
import gzip
import hashlib
import io
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

p=argparse.ArgumentParser(description=__doc__)
p.add_argument("run",type=Path);p.add_argument("out",type=Path)
a=p.parse_args()
def read(f):
    if not f.is_file():return []
    with f.open() as src:return list(csv.DictReader(src))
def wr(name,rs):
    file=a.out/name
    if not rs:file.write_text("status\nNO_QUALIFYING_OBSERVATION\n");return
    with file.open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(rs[0]),lineterminator="\n");w.writeheader();w.writerows(rs)
def packed(name,rs):
    with (a.out/name).open("wb") as raw:
        with gzip.GzipFile(fileobj=raw,mode="wb",mtime=0) as out:
            with io.TextIOWrapper(out) as f:
                w=csv.DictWriter(f,fieldnames=list(rs[0]),lineterminator="\n");w.writeheader();w.writerows(rs)
for suffix,dest in dict(validation="GEOMETRIC_PREDICTION_VALIDATION.csv",multires="MULTIRESOLUTION_GEOMETRY_RESULTS.csv",
                         selection="DISCRIMINATIVE_SELECTION_ABLATION.csv",coverage="CANDIDATE_COVERAGE_RESULTS.csv",
                         dense="DENSE_PEAK_DIAGNOSTICS.csv",bank="OFFLINE_CANDIDATE_POSES.csv").items():
    data=[r for f in sorted((a.run/"probes_final").glob(f"*_{suffix}.csv")) for r in read(f)]
    wr(dest,data)
details=[];support_dir=a.out/"geometry_points";support_dir.mkdir(exist_ok=True)
for file in sorted((a.run/"probes_final").glob("*_support.csv")):
    data=read(file)
    if not data:continue
    selected=[r for r in data if r["chosen"]=="1"]
    positive=[r for r in selected if float(r["margin_m2"])>0]
    packed(Path("geometry_points")/(file.stem+".csv.gz"),data)
    details.append(dict(frame=data[0]["frame"],map=data[0]["map"],common=len(data),kept=len(selected),
                        removed=len(data)-len(selected),positive=len(positive),
                        median_abs_gap_m=float(np.median([abs(float(r["gap_m"])) for r in selected])),
                        median_margin_m2=float(np.median([float(r["margin_m2"]) for r in selected])),
                        station_confirmation="MERGED_LEICA_ONLY"))
wr("PHYSICAL_STRUCTURE_SUPPORT.csv",details)

def poses(rs):
    return np.array([[[float(r[f"state{i}{j}"]) for j in range(4)] for i in range(4)] for r in rs])
def core_hash(value):
    h=hashlib.sha256()
    h.update(value["mean_before"].encode());h.update(value["covariance_before"].encode())
    return h.hexdigest()
trajectory=[];coverage=[];events=[];pairs=[];recovery=[];active=[];runtime=[];seeds=[]
for window in sorted((a.run/"replays").glob("*")):
    base_dir=window/"STATE_0"
    if not base_dir.is_dir():continue
    seed_values=set()
    for case in sorted(window.iterdir()):
        if not case.is_dir():continue
        for arm in sorted(case.iterdir()):
            receipt=arm/"receipt.json"
            if not receipt.is_file():continue
            result=json.loads(receipt.read_text())
            rs=read(arm/"trajectory.csv")
            base=read(base_dir/arm.name/"trajectory.csv")
            if not base:continue
            assert [q["stamp_ns"] for q in rs]==[q["stamp_ns"] for q in base]
            assert max(int(q["updates"]) for q in rs)<=1
            name=dict(window=window.name,protocol=case.name,arm=arm.name)
            t5=read(arm/"t5_events.csv")
            current_seed=read(arm/"t5_injection.csv")
            if current_seed:
                sig=core_hash(current_seed[0]);seed_values.add(sig)
                seeds.append(dict(**name,**current_seed[0],preinjection_state_sha256=sig))
            for r in rs:trajectory.append(dict(**name,**r))
            for r in t5:events.append(dict(**name,**r) if "arm" not in r else dict(**name,**{k:v for k,v in r.items() if k!="arm"}))
            for r in read(arm/"t5_pairs.csv"):pairs.append(dict(**name,**r))
            for r in read(arm/"t5_bank.csv"):coverage.append(dict(**name,**r))
            x,y=poses(rs),poses(base)
            delta=x[:,:3,3]-y[:,:3,3]
            deg=Rotation.from_matrix(np.transpose(y[:,:3,:3],(0,2,1))@x[:,:3,:3]).magnitude()*180/np.pi
            at=result["warmup"];pert=result["perturbation_m"]
            weak=np.abs(delta[at:,0]);strong=np.linalg.norm(delta[at:,1:3],axis=1)
            if len(weak)==0:continue
            frame=next((i for i in range(len(weak)-4) if (weak[i:i+5]<=.10).all()),None)
            def rms(v):return np.sqrt(np.mean(v*v))
            submitted=sum(int(q["submitted_switch"]) for q in t5)
            worsen=sum(1 for q in t5 if int(q["submitted_switch"]) and abs(delta[int(q["frame"]),0])>.50)
            rec=dict(**name,delta_m=pert,injection_index=at,total_scans=len(x),scans_after=len(weak),
                     first_weak_error_m=weak[0],final_weak_error_m=weak[-1],weak_rms_m=rms(weak),
                     strong_yz_rms_m=rms(strong),rotation_rms_deg=rms(deg[at:]),
                     recovery_frames_from_injection=frame if frame is not None else "",
                     outcome=("NO_INJECTION" if not pert else ("RECOVERED_5_FRAMES" if frame is not None else "NOT_RECOVERED")),
                     submitted_switch=submitted,switch_when_more_than_half_m_from_uninj=worsen,
                     reference="SAME_ARM_UNINJECTED_CAUSAL_REPLAY")
            recovery.append(rec)
            active.append(dict(**name,scans=len(rs),updates=result["physical_updates"],
                               triggered=sum(int(q["trigger"]) for q in t5),accepted=sum(int(q["accepted"]) for q in t5),
                               candidate_modes=sum(max(0,int(q["modes"])-1) for q in t5),
                               switched=submitted,fallbacks=sum(int(q["trigger"]) and not int(q["accepted"]) for q in t5),
                               relative_weak_rms_m=rec["weak_rms_m"],relative_yz_rms_m=rec["strong_yz_rms_m"],
                               reference_accuracy="CONTRACT_OPEN"))
            tail=read(arm/"t4_filter_tail.csv")
            outside=max(0.,result["seconds"]-sum(float(r["total_s"]) for r in rs))
            for metric,group in [("end_to_end_s",[r["total_s"] for r in rs]),("native_s",[r["normal_s"] for r in rs]),
                                  ("backend_tail_s",[r["backend_tail_s"] for r in tail]),
                                  ("cold_and_outside_frame_s",[outside])]+[
                     (key,[q[key] for q in t5 if int(q["trigger"]) or key=="det_s"])
                     for key in ("det_s","coarse_s","bank_s","geom_s","fine_s","guard_s")]:
                if not group:continue
                u=np.array(group,dtype=float)
                runtime.append(dict(**name,stage=metric,scans=len(u),first_s=u[0],median_s=np.median(u),p95_s=np.percentile(u,95),max_s=max(u)))
    if len(seed_values)>1:raise ValueError(f"warm-state mismatch in {window.name}")
wr("MODE_ADMISSION_RESULTS.csv",events)
wr("ONLINE_PAIRWISE_RESULTS.csv",pairs)
if coverage:packed("ONLINE_CANDIDATE_POSES.csv.gz",coverage)
wr("INJECTION_STATE_RECEIPT.csv",seeds)
wr("CONTROLLED_RECOVERY_RESULTS.csv",recovery)
wr("ACTIVE_LOCALIZATION_RESULTS.csv",active)
wr("RUNTIME_BREAKDOWN.csv",runtime)
if trajectory:packed("CAUSAL_TRAJECTORIES.csv.gz",trajectory)
def sum_by(fs,key):return sum(x[key] for x in fs)
summary=dict(task="P64-R3-Q11-R5-T5-GEOMETRIC-DISCRIMINATION-AND-WEAK-RECOVERY",
             frames=sorted(x["frame"] for x in details),runs=len(active),
             scanned=sum_by(active,"scans"),updates=sum_by(active,"updates"),mode_switches=sum_by(active,"switched"),
             physical_admissions=sum_by(active,"accepted"),recovery=recovery,
             reference_contract="OPEN_CONDITIONAL_SENSITIVITY_ONLY")
(a.out/"results.json").write_text(json.dumps(summary,indent=2)+"\n")
