"""Archive measured causal runs, candidate traces and native screening audits."""
import csv
import json
from collections import defaultdict
from pathlib import Path
import re
import sys

import numpy as np

root,out=map(Path,sys.argv[1:3])


def rows(path):
    if not path.exists():return []
    with path.open() as file:return list(csv.DictReader(file))


def writer(name,field_list,data):
    with (out/(name+".csv")).open("w") as file:
        handle=csv.writer(file,lineterminator="\n")
        handle.writerow(field_list.split(","))
        handle.writerows(data)


def stats(values):
    if not len(values):return [""]*3
    return [float(np.median(values)),float(np.percentile(values,95)),float(max(values))]


def complete(path):
    timer=Path(str(path)+".time.txt")
    return timer.exists() and "Exit status: 0" in timer.read_text()


def matrix(row,key):
    return np.array([float(row[f"{key}{i}{j}"]) for i in range(4) for j in range(4)]).reshape(4,4)


def rpe_pairs(sequence):
    errors=[]
    for i,(stamp,pose,reference) in enumerate(sequence):
        ids=[(abs(t-stamp-1_000_000_000),p,r) for t,p,r in sequence[i+1:]
             if abs(t-stamp-1_000_000_000)<=50_000_000]
        if ids:
            _,after,ref_after=min(ids,key=lambda a:a[0])
            relative=np.linalg.solve(np.linalg.solve(reference,ref_after),np.linalg.solve(pose,after))
            errors.append(np.linalg.norm(relative[:3,3]))
    return errors


screen,active,triggers,profiles,phases,poses,bank,traces=([] for _ in range(8))
runs={}
for path in sorted(root.glob("*/*/*")):
    if not path.is_dir() or not complete(path):continue
    region,arm,offset=path.parent.parent.name,path.parent.name,path.name
    warm=0 if "normal" in region else 12
    event={int(r["frame"]):r for r in rows(path/"t5_events.csv")}
    screening=[]
    for line in Path(str(path)+".stderr.log").read_text(errors="replace").splitlines():
        if "T10_SCREEN," in line:
            screening.append(line.split("T10_SCREEN,",1)[1].split(","))
        elif line.startswith("T9_FALLBACK,"):
            screening.pop()  # The frozen D2 recheck describes the same frame.
    if screening and len(screening)!=len(event):
        raise ValueError(f"{path}: {len(screening)} screens but {len(event)} events")
    for frame,fields in zip(sorted(event),screening):
        measured=bool(int(fields[5])) or region.startswith("audit")
        fields[10]=float(np.degrees(np.arccos(np.clip(float(fields[10]),0,1)))) if int(fields[3]) and measured else ""
        screen.append([region,arm,offset,frame,*fields])
    seq=rows(path/"trajectory.csv")
    control_path=path.parent/"0"
    control={int(r["frame"]):r for r in rows(control_path/"trajectory.csv")}
    baseline={int(r["frame"]):r for r in rows(path.parent.parent/"A"/"0"/"trajectory.csv")}
    performance=defaultdict(list)
    for item in rows(path/"t8_profile.csv"):
        if int(item["frame"])>=warm:
            performance[item["stage"],item["metric"]].append(float(item["value"])/(1e6 if item["unit"]=="ns" else 1))
    for (stage,metric), values in sorted(performance.items()):
        phases.append([region,arm,offset,stage,metric,len(values),*stats(values)])
    weak,strong,ape,attitude,complete_ns,scan_ms,recovery_ms,detect,profile_ms,normal_delta=([] for _ in range(10))
    lat,searches,admitted,switches,probes=0,0,0,0,0
    for row in seq:
        frame=int(row["frame"])
        if frame < warm:continue
        stamp=int(row["stamp_ns"])
        p=matrix(row,"state")
        pose=p[:3,3]
        poses.append([region,arm,offset,frame,stamp,int(row["updates"]),*p.ravel()])
        scan_ms.append(1000*float(row["total_s"]))
        if frame in control:
            ref=matrix(control[frame],"state")
            delta=pose-ref[:3,3]
            weak.append(delta[0]);strong.append(np.linalg.norm(delta[1:]));ape.append(np.linalg.norm(delta))
            attitude.append(np.degrees(np.arccos(np.clip((np.trace(ref[:3,:3].T@p[:3,:3])-1)/2,-1,1))))
            complete_ns.append((stamp,p,ref))
        if frame in baseline and offset=="0":
            normal_delta.append(np.linalg.norm(pose-matrix(baseline[frame],"state")[:3,3]))
        e=event.get(frame)
        if not e:continue
        detect.append(float(e["det_s"])*1000)
        if e["trigger"]!="1":continue
        searches+=int(e["slots"])>0
        admitted+=int(e["accepted"])
        switches+=int(e["submitted_switch"])
        probes+=e["status"]=="PROBE_NO_COMPETITIVE_MODE"
        t=sum(float(e[k])*1000 for k in ("det_s","coarse_s","bank_s","geom_s","fine_s","guard_s"))
        recovery_ms.append(t)
        profile_ms.append(float(e["bank_s"])*1000)
        if not lat and e["submitted_switch"]=="1":lat=scan_ms[-1]
    count=len(scan_ms)
    recovered=next((i+1 for i in range(len(weak)-2) if all(abs(x)<=.1 for x in weak[i:i+3])),None)
    rpe=rpe_pairs(complete_ns)
    rss=re.search(r"Maximum resident set size \(kbytes\): (\d+)",Path(str(path)+".time.txt").read_text())
    worst=max(map(abs,weak)) if weak else ""
    total=sum(scan_ms)
    active.append([region,arm,offset,count,searches,admitted,switches,recovered,weak[-1] if weak else "",
                   np.sqrt(np.mean(np.square(weak))) if weak else "",worst,
                   np.percentile(np.abs(weak),95) if weak else "",max(strong) if strong else "",
                   np.sqrt(np.mean(np.square(ape))) if ape else "",np.sqrt(np.mean(np.square(rpe))) if rpe else "",
                   max(attitude) if attitude else "",*stats(scan_ms),*stats(recovery_ms),lat or "",
                   1000*count/total if total else "",rss.group(1) if rss else ""])
    triggers.append([region,arm,offset,count,searches,searches/count if count else "",
                     probes,admitted,switches,recovered,lat or "",total,*stats(recovery_ms),
                     max(normal_delta) if normal_delta else ""])
    runs[f"{region}/{arm}/{offset}"]={
        "scans":count,"searches":searches,"recovery_frame":recovered,"switches":switches,
        "scan_ms":stats(scan_ms),"recovery_ms":stats(recovery_ms),"detector_ms":stats(detect),
        "final_proxy_weak_m":weak[-1] if weak else None}
    by_frame=defaultdict(list)
    for q in rows(path/"t5_bank.csv"):
        pose=[float(v) for v in q["pose"].split(";")]
        f=int(q["frame"])
        if f not in control: continue
        error=abs(pose[3]-float(control[f]["state03"]))
        bank.append([region,arm,offset,f,q["kind"],q["index"],q["u_m"],q["native_cost"],error,q["pose"]])
        by_frame[f].append((q,error))
    for f, candidates in by_frame.items():
        modes=sorted([(q,e) for q,e in candidates if q["kind"]=="MODE"],key=lambda a:float(a[0]["native_cost"]))
        slots=[(q,e) for q,e in candidates if q["kind"]=="SLOT"]
        if not modes or not slots:continue
        best_slot=min(slots,key=lambda a:a[1])
        best_mode=min(modes,key=lambda a:a[1])
        winner,winner_error=modes[0]
        profiles.append([region,arm,offset,f,len(slots),len(modes),best_slot[0]["u_m"],best_slot[1],
                         best_mode[0]["u_m"],best_mode[1],winner["u_m"],winner_error,
                         best_mode[1]<=.1,winner_error<=.1,event[f]["accepted"],
                         event[f]["bank_s"],event[f]["strong_m"],event[f]["rotation_deg"],event[f]["final_check"]])
        if f==warm and offset=="1.9":
            traces.append([region,arm,f,*winner["pose"].split(";")[3:12:4],
                           event[f]["submitted_pose"],event[f]["strong_m"],event[f]["final_check"]])

writer("DEGENERACY_SCREEN_RESULTS","region,arm,offset,frame,screen,risk,profile,native_valid,native_suspicious,ran_fine,weak,physical_weak,native_ratio,physical_ratio,axis_angle_deg,native_e0,native_e1,native_e2,physical_e0,physical_e1,physical_e2,native_hits,physical_hits,state,reason,innovation_m,normalized_innovation,score_drop,support_drop,detect_s",screen)
writer("TRIGGER_ABLATION_RESULTS","region,arm,offset,scans,searches,search_fraction,probe_no_competition,admissions,switches,recovery_frame,first_switch_scan_ms,sum_scan_ms,recovery_median_ms,recovery_p95_ms,recovery_max_ms,max_zero_injection_distance_from_A_m",triggers)
writer("SELECTIVE_PROFILE_RESULTS","region,arm,offset,frame,slots,modes,closest_slot_u_m,closest_slot_error_m,closest_mode_u_m,closest_mode_error_m,top1_u_m,top1_error_m,recall_100mm,top1_100mm,accepted,bank_s,guard_m,guard_deg,guard",profiles)
writer("ACTIVE_LOCALIZATION_RESULTS","region,arm,offset,scans,searches,admissions,switches,recovery_frame,final_weak_m,weak_rms_m,max_abs_weak_m,weak_abs_p95_m,max_strong_m,proxy_ate_rmse_m,proxy_rpe_1s_rmse_m,max_attitude_deg,scan_median_ms,scan_p95_ms,scan_max_ms,recovery_median_ms,recovery_p95_ms,recovery_max_ms,first_switch_scan_ms,processing_hz,peak_rss_kib",active)
writer("RUNTIME_BREAKDOWN","region,arm,offset,stage,metric,observations,median,p95,maximum",phases)
writer("CAUSAL_TRAJECTORIES","region,arm,offset,frame,stamp_ns,updates,"+",".join(f"m{i}{j}" for i in range(4) for j in range(4)),poses)
writer("CANDIDATE_BANK","region,arm,offset,frame,kind,index,u_m,cost,proxy_weak_error_m,pose",bank)
writer("FIRST_RECOVERY_TRACE","region,arm,frame,mode_x,mode_y,mode_z,submitted_pose,guard_m,guard",traces)
(out/"results.json").write_text(json.dumps({"base":"45d0f9f4248a23db737bd5d6ac1002735f49b442",
    "runs":runs,"trajectory_reference":"same-arm unperturbed proxy unless noted"},indent=2)+"\n")
