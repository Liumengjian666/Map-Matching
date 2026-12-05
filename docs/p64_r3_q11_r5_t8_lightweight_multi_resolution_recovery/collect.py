"""Summarize true replay timers and verify state/candidate parity."""
import argparse
from collections import defaultdict
import csv
import gzip
import json
from pathlib import Path
import re
import statistics as st

RUNS=("dev_A","dev_D","deep_D","normal_A","normal_D")
WALL=("imu_predict","native_ndt","native_diagnostics","detection","prepare","coarse_profile",
      "candidate_bank","mode_refinement","candidate_ranking","point_plane_refinement",
      "strong_guard","ukf_correct")
EXTRA=set(WALL[3:-1])


def read(p):
    with p.open() as f:
        return list(csv.DictReader(f))


def write(f,data):
    with f.open("w",newline="") as out:
        w=csv.DictWriter(out,fieldnames=list(data[0]),lineterminator="\n")
        w.writeheader()
        w.writerows(data)


def percentile(values,q):
    arr=sorted(values)
    ind=q*(len(arr)-1)
    i=int(ind)
    f=ind-i
    return arr[i]*(1-f)+arr[min(i+1,len(arr)-1)]*f


def parity(old,new):
    a,b=read(old/"trajectory.csv"),read(new/"trajectory.csv")
    assert len(a)==len(b)
    names=[k for k in a[0] if re.fullmatch(r"(pred|ndt|state)[0-3][0-3]",k)]
    diff=max(abs(float(x[k])-float(y[k])) for x,y in zip(a,b) for k in names)
    assert diff<1.e-6, (old,new,diff)
    for tag in ("stamp_ns","updates","iterations","converged"):
        assert tuple(x[tag] for x in a)==tuple(x[tag] for x in b), (old,new,tag)
    for table,fields in (("t5_events.csv",("frame","trigger","accepted","switched","submitted_switch","slots","modes","final_check")),
                         ("t5_bank.csv",("frame","kind","index","u_m","native_cost","pose"))):
        left,right=read(old/table),read(new/table)
        assert [tuple(x[k] for k in fields) for x in left]==[tuple(x[k] for k in fields) for x in right],(old,new,table)
    return diff


def main(run,out,old):
    combined=[]
    summaries=[]
    s={}
    for label in RUNS:
        folder=run/label
        traj=read(folder/"trajectory.csv")
        event={int(r["frame"]):r for r in read(folder/"t5_events.csv")}
        expected=12 if label.startswith("normal") else 24
        assert len(traj)==expected
        frames=list(range(0 if label.startswith("normal") else 12,len(traj)))
        stats={}
        for r in read(folder/"t8_profile.csv"):
            i=int(r["frame"])
            key=(r["stage"],r["metric"],r["unit"])
            stats[(i,)+key]=int(r["value"])
            combined.append(dict(replay=label,frame=i,stage=key[0],metric=key[1],unit=key[2],value=r["value"]))
        def add(scope,phase,metric,unit,values):
            rec=dict(replay=label,scope=scope,stage=phase,metric=metric,unit=unit,
                     frames=len(values),executed=sum(x>0 for x in values),median=st.median(values),
                     p95=percentile(values,.95),maximum=max(values),first=values[0])
            summaries.append(rec)
            return rec
        end=[float(traj[i]["total_s"])*1000 for i in frames]
        r=add("post_warmup","scan_end_to_end","wall","ms",end)
        get=lambda i,p,m,u:stats.get((i,p,m,u),0)
        recovery=[sum(get(i,j,"wall","ns") for j in EXTRA)*1e-6 for i in frames]
        rm=add("post_warmup","recovery_inclusive","wall","ms",recovery)
        residual_after_bank=[r-get(i,"candidate_bank","wall","ns")*1e-6 for r,i in zip(recovery,frames)]
        residual_after_bank_modes=[r-get(i,"mode_refinement","wall","ns")*1e-6 for r,i in zip(residual_after_bank,frames)]
        if label=="dev_D":
            for name,values in (("remaining_if_bank_free",residual_after_bank),("remaining_if_bank_and_modes_free",residual_after_bank_modes)):
                add("counterfactual_accounting_only",name,"wall","ms",values)
            s["zero_cost_diagnostic"]={"remaining_if_bank_free_ms":st.median(residual_after_bank),
                                       "remaining_if_bank_and_modes_free_ms":st.median(residual_after_bank_modes),
                                       "non_search_first_ms":residual_after_bank_modes[0]}
        phases={}
        for phase in WALL:
            vals=[get(i,phase,"wall","ns")*1.e-6 for i in frames]
            if any(vals) or phase in ("candidate_bank","point_plane_refinement","detection","strong_guard"):
                phases[phase]=add("post_warmup",phase,"wall","ms",vals)
        for phase,metric,unit in sorted({key[1:] for key in stats if key[2]!="wall"}):
            vals=[get(i,phase,metric,unit)*(1e-6 if unit=="ns" else 1.) for i in frames]
            if any(vals):
                add("nested_nonadditive",phase,metric,"ms" if unit=="ns" else unit,vals)
        for scope,mask in (("post_warmup",frames),("first_committed_switch",[i for i in frames if int(event.get(i,{}).get("submitted_switch",0))][:1])):
            if not mask:
                continue
            for key in ("slots","modes","trigger","submitted_switch"):
                add(scope,"event",key,"count",[int(event.get(i,{}).get(key,0)) for i in mask])
            if scope=="first_committed_switch":
                for phase in WALL:
                    add(scope,phase,"wall","ms",[get(i,phase,"wall","ns")*1e-6 for i in mask])
        source=("replay_normal/STATE_0" if label.startswith("normal") else "replay_development/STATE_1.9")+"/"+label[-1]
        delta=parity(old/"run/t7_adaptive"/source,folder)
        rss=int(re.search(r"Maximum resident set size \(kbytes\):\s+(\d+)",(run/(label+".resources.txt")).read_text())[1])
        add("whole_process","process","peak_rss","KiB",[rss])
        s[label]=dict(scan_ms=r["median"],recovery_ms=rm["median"],first_recovery_ms=rm["first"],
                      tracked=len(traj),triggered=sum(int(event.get(i,{}).get("trigger",0)) for i in frames),
                      switches=sum(int(event.get(i,{}).get("submitted_switch",0)) for i in frames),
                      bank_ms=phases.get("candidate_bank",{}).get("median",0),
                      phase_medians_ms={p:v["median"] for p,v in phases.items()},peak_rss_kib=rss,max_pose_difference_from_t7=delta)
    pos=read(run/"dev_D"/"trajectory.csv")[-1]
    ref=read(old/"run/t7_adaptive/replay_development/STATE_0/D/trajectory.csv")[-1]
    s["controlled_final_weak_proxy_m"]=float(pos["state03"])-float(ref["state03"])
    s["stage"]={"A":"MEASURED_FROZEN_REPLAY", "B":"ORIGINAL_SOURCES_COMPARED",
                "C":"THEORY_ONLY", "D":"PROTOCOL_ONLY",
                "natural_loss":"NOT_QUALIFIED_THIS_STAGE", "online_new_algorithms":"NOT_RUN_BY_SCOPE"}
    modes=[r for r in read(run/"dev_D"/"t5_bank.csv") if r["frame"]=="12" and r["kind"]=="MODE"]
    write(out/"FIRST_RECOVERY_MODE_SCORES.csv",modes)
    timed=run/"actual_kernel_counts.csv"
    write(timed,combined)
    (out/"PROFILE_FRAME_COUNTERS.csv.gz").write_bytes(gzip.compress(timed.read_bytes(),mtime=0))
    write(out/"RUNTIME_BREAKDOWN.csv",summaries)
    (out/"results.json").write_text(json.dumps(s,indent=2)+"\n")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for key in ("run","out","old"):p.add_argument(key,type=Path)
    main(**vars(p.parse_args()))
