"""Aggregate ROS1 architecture experiments and evaluate transport equivalence."""
import csv
import json
from pathlib import Path
import sys

import numpy as np

from evaluate import rows, stat, write

work,out=map(Path,sys.argv[1:3])
ros=work/"ros"
names={
    "a_memory":("E3","A","memory",False),
    "e0_memory":("E4","E0","memory",True),
    "t10_memory_core":("E3","T10","memory",False),
    "t10_disk_visual":("E4_construct","T10","disk",True),
    "t10_memory_visual":("E4_construct","T10","memory",True),
    "t10_disk_serialized":("E4","T10","disk",True),
    "t10_memory_serialized":("E4","T10","memory",True),
}


def resource_file(folder):
    path=folder/"resources.json"
    return json.loads(path.read_text()) if path.is_file() else {}


def same_transport(a,b):
    seq=[rows(base/"track/trajectory.csv") for base in (a,b)]
    accepted=[rows(base/"track/t11_policy.csv") for base in (a,b)]
    keys=["stamp_ns","updates"]+[f"state{i}{j}" for i in range(4) for j in range(4)]
    assert len(seq[0])==len(seq[1]) and seq[0]
    stamps_equal=all(x[key]==y[key] for x,y in zip(*seq) for key in ["stamp_ns","updates"])
    pose_equal=all(x[key]==y[key] for x,y in zip(*seq) for key in keys)
    max_difference=max(abs(float(x[key])-float(y[key])) for x,y in zip(*seq) for key in keys[2:])
    return {"frames":len(seq[0]),"identical_stamps_and_updates":stamps_equal,"identical_pose":pose_equal,
            "maximum_pose_element_delta":max_difference,"identical_risk_and_decisions":accepted[0]==accepted[1]}


def main():
    executive, detail, fusion=[],[],[]
    for name,(arch,arm,transport,viz) in names.items():
        directory=ros/name
        folder=directory/"session"
        if not (directory/"topics.txt").is_file():continue
        timing=rows(folder/"timing.csv")
        trajectory=rows(folder/"track/trajectory.csv")
        imu=rows(folder/"track/t10_prediction_timing.csv")
        resource=resource_file(folder)
        largest=max(int(x["peak_backlog"]) for x in timing)
        source_backlog=[int(x["backlog"]) for x in timing]
        arrival=int(timing[0]["arrival_mono_ns"])
        last=int(timing[-1]["output_mono_ns"])
        qty=len(timing)
        md=stat([float(x["latency_ms"]) for x in timing])
        tx=[
            ("bridge_latency",[float(x["latency_ms"]) for x in timing]),
            ("pcd_read",[float(x["load_ms"]) for x in rows(folder/"track/t11_paths.csv")]),
            ("cpp_scan",[float(x["total_s"])*1000 for x in trajectory]),
        ]
        paths={}
        for row in rows(folder/"bridge_stages.csv"):
            paths.setdefault(row["phase"],[]).append(float(row["wall_ms"]))
        for name_stage,values in tx+list(paths.items()):
            avg,median,p95,maximum=stat(values)
            detail.append(dict(window="west",trial=name,arm=arm,architecture=arch,stage=name_stage,
                   frames=len(values),hz="",mean_ms=avg,median_ms=median,p95_ms=p95,max_ms=maximum,
                   cpu_percent=resource.get("cpu_percent_processes_over_loop_wall",""),
                   peak_rss_kib=resource.get("child_peak_rss_kib",""),map_index_rss_delta_kib=""))
        policy=rows(folder/"track/t11_policy.csv")
        switches=sum(x["switch"]=="1" for x in policy)
        rec=sum(x["path"]=="full" for x in policy)
        probes=sum(x["path"]=="probe" for x in policy)
        executive.append(dict(test=name,stage=arch,arm=arm,transport=transport,graphics=viz,frames=qty,
             output_hz=1e9*qty/(last-arrival),
             received_hz=1e9*(qty-1)/(int(timing[-1]["arrival_mono_ns"])-arrival),
             latency_mean_ms=md[0],latency_median_ms=md[1],latency_p95_ms=md[2],latency_max_ms=md[3],
             peak_backlog=largest,last_backlog=source_backlog[-1],
             stamp_lag_max_ms=max(float(x["stamp_lag_ms"]) for x in timing),
             full_searches=rec,probes=probes,switches=switches,
             max_predict_wall_gap_ms=max(float(x["maximum_predict_wall_gap_ms"]) for x in imu),
             max_predict_sensor_gap_ms=max(float(x["maximum_predict_sensor_gap_ms"]) for x in imu),
             bridge_cpu_s=resource.get("bridge_cpu_s",""),child_cpu_s=resource.get("child_cpu_s",""),
             bridge_peak_rss_kib=resource.get("bridge_peak_rss_kib",""),
             child_peak_rss_kib=resource.get("child_peak_rss_kib",""),
             updates_max=max(int(x["updates"]) for x in trajectory)))
    for case in ("0","1.9"):
        folder=work/"fusion_timing"/case
        if not folder.is_dir():continue
        policies={r["frame"]:r for r in rows(folder/"t11_policy.csv")}
        scan={r["frame"]:r for r in rows(folder/"trajectory.csv")}
        phases={}
        for r in rows(folder/"t8_profile.csv"):
            if r["metric"]=="wall":
                phases.setdefault(r["frame"],{})[r["stage"]]=float(r["value"])/1e6
        for event in rows(folder/"t5_events.csv"):
            i=event["frame"]
            branch=policies.get(i,{})
            core=phases.get(i,{})
            fusion.append(dict(injection_m=case,frame=i,stamp_ns=event["stamp_ns"],risk=branch.get("risk_state"),
                 reason=branch.get("reason"),path=branch.get("path"),switch=event["submitted_switch"],
                 detector_ms=float(event["det_s"])*1000,coarse_ms=float(event["coarse_s"])*1000,
                 candidate_ms=float(event["bank_s"])*1000,point_plane_ms=float(event["fine_s"])*1000,
                 guard_ms=float(event["guard_s"])*1000,imu_ms=core.get("imu_predict",0),
                 ndt_ms=core.get("native_ndt",0),ukf_ms=core.get("ukf_correct",0),
                 scan_ms=float(scan[i]["total_s"])*1000))
    write(out/"ROS1_RUNTIME.csv",executive)
    write(out/"ROS1_STAGE_RESULTS.csv",detail)
    combined=rows(out/"SYSTEM_RUNTIME_RESULTS.csv")
    combined=[r for r in combined if r["architecture"] in {"E1","E2"}]
    write(out/"SYSTEM_RUNTIME_RESULTS.csv",combined+detail)
    write(out/"FROZEN_FUSIONPORTABLE_PATH_TIMING.csv",fusion)
    a=ros/"t10_disk_serialized"/"session"
    b=ros/"t10_memory_serialized"/"session"
    if (a.parent/"topics.txt").is_file() and (b.parent/"topics.txt").is_file():
        equivalence=same_transport(a,b)
        (out/"TRANSPORT_EQUIVALENCE.json").write_text(json.dumps(equivalence,indent=2)+"\n")
        assert equivalence["identical_stamps_and_updates"] and equivalence["identical_pose"] and equivalence["identical_risk_and_decisions"]


if __name__=="__main__":main()
