"""Independent fixed-map accuracy, controlled recovery and C++ stage timings."""
import argparse
import csv
import json
from pathlib import Path
import re
import statistics

import numpy as np
from scipy.spatial.transform import Rotation

CONFIG=json.loads(Path(__file__).with_name("protocol.json").read_text())


def rows(path):
    if not path.is_file():return []
    with path.open() as f:return list(csv.DictReader(f))


def write(path,records):
    if not records:return
    with path.open("w") as f:
        out=csv.DictWriter(f,fieldnames=list(dict.fromkeys(key for row in records for key in row)),lineterminator="\n")
        out.writeheader()
        out.writerows(records)


def pose(row,name):
    return np.array([float(row[f"{name}{i}{j}"]) for i in range(4) for j in range(4)]).reshape(4,4)


def angles(rotations):
    return np.rad2deg(Rotation.from_matrix(rotations).magnitude())


def rms(array):
    return float(np.sqrt(np.mean(np.square(array)))) if len(array) else None


def stat(array):
    if not len(array):return (None,None,None,None)
    return (float(np.mean(array)),float(np.median(array)),float(np.percentile(array,95)),float(np.max(array)))


def time_details(path):
    timer=Path(str(path)+".time.txt")
    if not timer.is_file():return {}
    values={}
    for line in timer.read_text().splitlines():
        if ": " in line:
            key,value=line.strip().split(": ",1)
            values[key]=value
    return values


def metrics(run,expected,reference,normals,window,trial,arm):
    available=rows(run/"trajectory.csv")
    expected_stamps=[int(r.split()[0]) for r in expected.read_text().splitlines()]
    supplied={int(q["stamp_ns"]):q for q in available if int(q["stamp_ns"]) in reference}
    stamps=[s for s in expected_stamps if s in supplied]
    keys=dict(window=window,trial=trial,arm=arm)
    timer=time_details(run)
    if not stamps:return {**keys,"expected":len(expected_stamps),"outputs":0},None,[],[]
    seq=[supplied[s] for s in stamps]
    tracks=np.array([pose(r,"state") for r in seq])
    truth=np.array([reference[s] for s in stamps])
    axis=np.array([1.,0.,0.])
    error=tracks[:,:3,3]-truth[:,:3,3]
    weak=error@axis
    strong=np.linalg.norm(error-weak[:,None]*axis,axis=1)
    ape=np.linalg.norm(error,axis=1)
    orientation=angles(np.swapaxes(truth[:,:3,:3],1,2)@tracks[:,:3,:3])
    target=np.asarray(stamps,dtype=np.int64)+int(CONFIG["rpe_seconds"]*1e9)
    j=np.searchsorted(stamps,target)
    m=(j>0)&(j<len(stamps))
    initial=np.flatnonzero(m)
    ends=j[m]
    times=np.asarray(stamps,dtype=np.int64)
    ends=np.where(abs(times[ends]-target[initial])<=abs(times[ends-1]-target[initial]),ends,ends-1)
    match=abs(times[ends]-target[initial])<=int(CONFIG["rpe_timestamp_tolerance_ms"]*1e6)
    initial,ends=initial[match],ends[match]
    rt=np.linalg.inv(truth[initial])@truth[ends]
    et=np.linalg.inv(tracks[initial])@tracks[ends]
    relative=np.linalg.inv(rt)@et
    rpe_pos=np.linalg.norm(relative[:,:3,3],axis=1)
    rpe_ang=angles(relative[:,:3,:3]) if len(relative) else np.array([])
    policy={int(r["stamp_ns"]):r for r in rows(run/"t11_policy.csv")}
    recovery={int(r["stamp_ns"]):r for r in rows(run/"t5_events.csv")}
    timing={int(r["stamp_ns"]):r for r in rows(run/"t11_paths.csv")}
    indexed={r["stage"]:int(r["rss_kib"]) for r in rows(run/"t11_index_memory.csv")}
    elapsed=np.array([float(r["total_s"])*1000 for r in seq])
    updates=[int(r["updates"]) for r in seq]
    assert max(updates)<=1
    cycles=sum(elapsed)
    wall_text=next((value for key,value in timer.items() if key.startswith("Elapsed (wall clock)")),None)
    wall=sum(float(v)*60**i for i,v in enumerate(reversed(wall_text.split(":")))) if wall_text else None
    accuracy={**keys,"expected":len(expected_stamps),"outputs":len(stamps),
              "output_ratio":len(stamps)/len(expected_stamps),"map_update_ratio":sum(updates)/len(expected_stamps),
              "tracked_under_0p5m_ratio":sum(ape<=.5)/len(expected_stamps),
              "ate_rmse_m":rms(ape),"ate_median_m":float(np.median(ape)),"ate_p95_m":float(np.percentile(ape,95)),
              "ate_max_m":float(np.max(ape)),"rpe_pairs":len(relative),"rpe_translation_rmse_m":rms(rpe_pos),
              "rpe_rotation_rmse_deg":rms(rpe_ang),"attitude_rmse_deg":rms(orientation),
              "weak_rmse_m":rms(weak),"strong_rmse_m":rms(strong),
              "weak_abs_p95_m":float(np.percentile(abs(weak),95)),"strong_p95_m":float(np.percentile(strong,95)),
              "processing_hz":1000*len(stamps)/cycles,"scan_median_ms":stat(elapsed)[1],
              "scan_p95_ms":stat(elapsed)[2],"scan_max_ms":stat(elapsed)[3],
              "peak_rss_kib":timer.get("Maximum resident set size (kbytes)",""),"exit":timer.get("Exit status","")}
    criterion=CONFIG["independent_recovery"]
    n=criterion["consecutive_scans"]
    good=(abs(weak)<=criterion["position_m"])&(strong<=criterion["strong_m"])&(orientation<=criterion["attitude_deg"])
    qualified=np.flatnonzero(np.convolve(good,np.ones(n,dtype=int),"valid")==n) if len(good)>=n else []
    i=int(qualified[0]) if len(qualified) else None
    post=np.asarray(abs(weak[i+n:])>.5,dtype=int) if i is not None else np.array([],dtype=int)
    outbreak=np.flatnonzero(np.diff(np.r_[0,post,0]))
    relocks=sum(stamps[i+n+right-1]-stamps[i+n+left]>=1_000_000_000
                for left,right in zip(outbreak[::2],outbreak[1::2]))
    modes=0
    wrong=0
    for stamp,item in recovery.items():
        if item["submitted_switch"]!="1" or stamp not in reference:continue
        modes+=1
        selected=np.fromstring(item["submitted_pose"],sep=";").reshape(4,4)
        ref=reference[stamp]
        e=selected[:3,3]-ref[:3,3]
        a=angles((ref[:3,:3].T@selected[:3,:3])[None,:,:])[0]
        wrong+=bool(abs(e[0])>criterion["position_m"] or np.linalg.norm(e[1:])>criterion["strong_m"] or a>criterion["attitude_deg"])
    searches=sum(int(r["slots"])>0 for r in recovery.values())
    recovered=None if trial=="normal" else dict(
        **accuracy,recovered=i is not None,recovery_first_frame_1based=i+1 if i is not None else None,
        confirmed_scan=i+n if i is not None else None,recovery_wall_ms=float(np.sum(elapsed[:i+n])) if i is not None else None,
        recovery_sensor_s=(stamps[i+n-1]-stamps[0])/1e9 if i is not None else None,searches=searches,
        switches=modes,rejected_by_reference=wrong,recurrent_loss_1s=relocks)
    core=dict(**keys,architecture="E1" if arm=="A" else "E2",stage="total",
              frames=len(stamps),hz=1000*len(stamps)/cycles,mean_ms=stat(elapsed)[0],median_ms=stat(elapsed)[1],
              p95_ms=stat(elapsed)[2],max_ms=stat(elapsed)[3],cpu_percent=timer.get("Percent of CPU this job got",""),
              peak_rss_kib=timer.get("Maximum resident set size (kbytes)",""),
              process_wall_hz=len(stamps)/wall if wall else "",
              map_index_rss_delta_kib=indexed.get("after_active_indexes",0)-indexed.get("after_map_load",0))
    runtime=[core]
    stages={key:[] for key in ["load_pcd","voxel","normal","weak_low_risk","probe","full"]}
    if recovery:
        stages["detector_total"]=[float(r["det_s"])*1000 for r in recovery.values()]
    for r,stamp,ms in zip(seq,stamps,elapsed):
        branch=policy.get(stamp,{}).get("path","normal")
        if arm in {"ICP","MRNDT","GICP"}: branch="baseline_registration"
        stages.setdefault(branch,[]).append(ms)
        if stamp in timing:
            stages["load_pcd"].append(float(timing[stamp]["load_ms"]))
            stages["voxel"].append(float(timing[stamp]["voxel_ms"]))
    for r in rows(run/"t8_profile.csv"):
        if r["metric"]=="wall":
            stages.setdefault("core/"+r["stage"],[]).append(float(r["value"])/1e6)
    for name,values in stages.items():
        avg,md,p95,mx=stat(values)
        runtime.append({**core,"stage":name,"frames":len(values),"hz":"","mean_ms":avg,"median_ms":md,"p95_ms":p95,"max_ms":mx})
    for branch in ["probe","full"]:
        work=[]
        for time,r in recovery.items():
            if arm in {"D0","E0","T10"} and policy.get(time,{}).get("path")==branch:
                work.append(sum(float(r[s])*1000 for s in ("det_s","coarse_s","bank_s","geom_s","fine_s","guard_s")))
        avg,md,p95,mx=stat(work)
        runtime.append({**core,"stage":branch+"_module_only","frames":len(work),"hz":"","mean_ms":avg,
                        "median_ms":md,"p95_ms":p95,"max_ms":mx})
    trace=[]
    for stamp,t,r,p,w,s,a,rot,ms,update in zip(stamps,tracks,truth,ape,weak,strong,error,orientation,elapsed,updates):
        status=policy.get(stamp,{})
        trace.append({**keys,"stamp_ns":stamp,"t_s":(stamp-stamps[0])/1e9,
                      "x":float(t[0,3]),"y":float(t[1,3]),"ref_x":float(r[0,3]),"ref_y":float(r[1,3]),
                      "ape_m":float(p),"weak_signed_m":float(w),"strong_m":float(s),
                      "error_x_m":float(a[0]),"error_y_m":float(a[1]),"error_z_m":float(a[2]),
                      "attitude_deg":float(rot),"scan_ms":float(ms),"update":update,
                      "risk":status.get("risk_state",""),"reason":status.get("reason",""),
                      "path":status.get("path","native_or_baseline"),"switch":status.get("switch","0")})
    return accuracy,recovered,runtime,trace


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("assets",type=Path)
    p.add_argument("runs",type=Path)
    p.add_argument("out",type=Path)
    args=p.parse_args()
    accuracy,recovery,runtime,trace=([] for _ in range(4))
    for folder in sorted(args.runs.glob("*/*/*")):
        if not folder.is_dir() or "Exit status" not in time_details(folder):continue
        trial,window,arm=folder.parent.name,folder.parent.parent.name,folder.name
        ref_file=args.assets/window/"reference.tsv"
        if not ref_file.is_file():continue
        reference={int(v[0]):np.asarray(v[2:],dtype=float).reshape(4,4)
                   for v in (line.split() for line in ref_file.read_text().splitlines())}
        mode="full" if trial=="normal" else "controlled"
        expected=args.assets/window/mode/"scans.tsv"
        a,r,t,s=metrics(folder,expected,reference,None,window,trial,arm)
        if trial=="normal":accuracy.append(a)
        if r is not None:recovery.append(r)
        runtime.extend(t)
        trace.extend(s)
    write(args.out/"INDEPENDENT_ACCURACY_RESULTS.csv",accuracy)
    write(args.out/"RECOVERY_ROBUSTNESS_RESULTS.csv",recovery)
    write(args.out/"SYSTEM_RUNTIME_RESULTS.csv",runtime)
    write(args.out/"TIMESERIES.csv",trace)


if __name__=="__main__":main()
