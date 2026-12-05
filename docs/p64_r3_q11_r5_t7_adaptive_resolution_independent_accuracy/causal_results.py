"""Summarize actual one-update causal tracks against the unperturbed branch."""
import argparse
import gzip
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from independent import rows, write, BODY


ARMS="ABDJK"


def column_matrix(row,tag):
    return np.array([[float(row[f"{tag}{i}{j}"]) for j in range(4)] for i in range(4)])


def summary(run,out):
    output=[]
    details=[]
    tracks=[]
    for key in ("development","transfer","normal"):
        base=run/("replay_"+key)
        zero={arm:rows(base/"STATE_0"/arm/"trajectory.csv") for arm in ARMS}
        for perturb in ("0",) if key=="normal" else ("0","1.9"):
            loc=base/("STATE_"+perturb)
            states=[rows(loc/arm/"t5_injection.csv")[0] for arm in ARMS]
            for field in ("mean_before","covariance_before","stamp_ns"):
                assert len({s[field] for s in states})==1
            frame0=int(states[0]["frame"])
            for arm in ARMS:
                trajectory=rows(loc/arm/"trajectory.csv")
                dirs={r["frame"]:r for r in rows(loc/arm/"directional.csv")}
                events={r["frame"]:r for r in rows(loc/arm/"t5_events.csv")}
                weak_changes=[];weak_ref=[];strong=[];rot=[];active=0;dropped=0
                diffs=[]
                first=None
                begin_delta=None
                for idx,(r,a,s) in enumerate(zip(trajectory,zero["A"],zero[arm])):
                    assert int(r["updates"])<=1 and r["stamp_ns"]==a["stamp_ns"]==s["stamp_ns"]
                    post=column_matrix(r,"state")
                    pred=column_matrix(r,"pred")
                    native=column_matrix(r,"ndt")
                    reference=column_matrix(a,"state")
                    ref_same=column_matrix(s,"state")
                    e=post[:3,3]-reference[:3,3]
                    recovered=post[:3,3]-ref_same[:3,3]
                    w=np.array([1.,0.,0.])
                    local=dirs.get(r["frame"])
                    if local and local["action"]!="N":
                        w=np.array([float(local["axis_"+i]) for i in "xyz"])
                        assert abs(np.linalg.norm(w)-1.)<1e-4
                        dropped+=1
                    t5=events.get(r["frame"],{})
                    switch=int(t5.get("submitted_switch",0))
                    active+=switch
                    if idx>=frame0:
                        weak_changes.append(float(w@(post[:3,3]-pred[:3,3])))
                        weak_ref.append(float(recovered[0]))
                        strong.append(float(np.linalg.norm(e[1:])))
                        rot.append(np.rad2deg(Rotation.from_matrix(reference[:3,:3].T@post[:3,:3]).magnitude()))
                        diffs.append(float(e[0]))
                        if first is None and abs(recovered[0])<=.20:
                            first=idx-frame0
                        if begin_delta is None:
                            begin_delta=float(recovered[0])
                    tracks.append(dict(window=key,arm=arm,perturbation_m=perturb,**r))
                    details.append(dict(window=key,arm=arm,perturbation_m=perturb,frame=idx,stamp_ns=r["stamp_ns"],
                        weak_error_vs_zero_same_arm_m=recovered[0],weak_delta_vs_zero_native_m=e[0],
                        weak_native_innovation_m=float(w@(native[:3,3]-pred[:3,3])),
                        weak_posterior_delta_m=float(w@(post[:3,3]-pred[:3,3])),
                        axis_map=BODY(w),label=local["action"] if local else "N",matching_switch=switch,
                        detection_ms=float(local["det_s"])*1000 if local else "",scan_ms=float(r["total_s"])*1000,
                        map_updates=r["updates"]))
                dt=[float(r["total_s"])*1000 for r in trajectory[frame0:]]
                output.append(dict(window=key,arm=arm,perturbation_m=perturb,role="T7_DIRECTIONAL_ROBUSTNESS" if arm in "JK" else "MATURE_OR_FROZEN_CONTROL",
                     frames=len(trajectory),warmup=frame0,common_complete_state=True,directional_frames=dropped,
                     mode_switches=active,actual_map_updates=sum(int(r["updates"]) for r in trajectory),max_single_frame_updates=max(int(r["updates"]) for r in trajectory),
                     first_post_abs_weak_vs_same_arm_m=abs(begin_delta),final_weak_signed_vs_same_arm_m=weak_ref[-1],
                     weak_rmse_vs_same_arm_m=np.sqrt(np.mean(np.square(weak_ref))),
                     final_weak_signed_vs_native_m=diffs[-1],weak_rmse_vs_native_m=np.sqrt(np.mean(np.square(diffs))),
                     strong_lateral_rmse_vs_native_m=np.sqrt(np.mean(np.square(strong))),
                     reference_rotation_rmse_deg=np.sqrt(np.mean(np.square(rot))),
                     recovery_frames=first if first is not None else "NOT_RECOVERED",
                     median_ms=np.median(dt),p95_ms=np.percentile(dt,95),maximum_ms=max(dt)))
    write(out/"ACTIVE_LOCALIZATION_RESULTS.csv",output)
    write(out/"DIRECTIONAL_UPDATE_RESULTS.csv",details)
    csvpath=run/"CAUSAL_TRAJECTORIES.csv"
    write(csvpath,tracks)
    (out/"CAUSAL_TRAJECTORIES.csv.gz").write_bytes(gzip.compress(csvpath.read_bytes(),mtime=0))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("run",type=Path)
    p.add_argument("out",type=Path)
    a=p.parse_args()
    summary(a.run,a.out)
