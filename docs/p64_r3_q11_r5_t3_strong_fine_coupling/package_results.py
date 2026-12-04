"""Publish conditional profiles, relative causal metrics and genuine point evidence."""
import argparse
import csv
import gzip
import hashlib
import io
import json
from pathlib import Path
import shutil

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

from fixture import records,write


def pose(r):
    return np.array([[float(r[f"state{i}{j}"]) for j in range(4)] for i in range(4)])


def gzip_table(path,rows):
    with path.open("wb") as f:
        with gzip.GzipFile(filename="",fileobj=f,mode="wb",mtime=0) as gz:
            with io.TextIOWrapper(gz,encoding="utf-8",newline="") as h:
                w=csv.DictWriter(h,fieldnames=list(rows[0]),lineterminator="\n")
                w.writeheader();w.writerows(rows)


def active(work):
    summary=[]; raw=[]; runtime=[]
    for start,arms in ((0,"AD"),(1347,"ABCDEFG"),(1467,"ABCDEFG")):
        directory=work/f"causal_{start}"
        base=records(directory/"A/trajectory.csv")
        init=np.array([pose(z) for z in base])
        if (directory/"E_S.json").exists():
            arms=list(arms)+["E_S"]
        for a in arms:
            method=directory/a
            stats=json.loads((directory/f"{a}.json").read_text())
            if stats["exit"] or stats["largest_update_count"]>1:
                raise ValueError("causal arm invalid")
            track=records(method/"trajectory.csv")
            if [q["stamp_ns"] for q in track]!=[q["stamp_ns"] for q in base]:
                raise ValueError("arms have different scan times")
            fine=records(method/"t3_events.csv")
            t=np.array([pose(z) for z in track])
            trans=t[:,:3,3]-init[:,:3,3]
            rot=(Rotation.from_matrix(init[:,:3,:3]).inv()*Rotation.from_matrix(t[:,:3,:3])).magnitude()
            total=np.array([float(z["total_s"]) for z in track])
            observed_events={int(z["stamp_ns"]):z for z in fine if int(z["admitted"])}
            times=np.array([v for v,z in zip(total,track) if int(z["stamp_ns"]) in observed_events])
            if a=="B":
                r2=records(method/"r2_events.csv")
                r2_update=sum(z["actual"].startswith("R2_") for z in r2)
            else:r2_update=0
            summary.append(dict(window=start,arm=a,scans=len(track),updates=stats["map_updates"],
                physical_trigger_count=sum(int(z["trigger"]) for z in fine),fine_substitutions=len(observed_events),
                r2_substitutions=r2_update,
                map_x_delta_rms_m=float(np.sqrt(np.mean(trans[:,0]**2))),
                transverse_delta_rms_m=float(np.sqrt(np.mean(np.sum(trans[:,1:]**2,axis=1)))),
                position_delta_p95_m=float(np.quantile(np.linalg.norm(trans,axis=1),.95)),
                yaw_and_tilt_full_delta_rms_deg=float(np.rad2deg(np.sqrt(np.mean(rot**2)))),
                relative_position_increment_rms_m=float(np.sqrt(np.mean(np.sum(np.diff(trans,axis=0)**2,axis=1)))),
                comparison="SAME_WINDOW_CAUSAL_ARM_A_NOT_ABSOLUTE"))
            runtime.append(dict(scope="CAUSAL",window=start,arm=a,scans=len(track),submissions=len(observed_events),
              wall_s=stats["whole_runner_s"],median_frame_s=float(np.median(total)),frame_p95_s=np.quantile(total,.95),
              activated_p95_s=np.quantile(times,.95) if len(times) else "",maximum_s=max(total),
              summed_native_search_s=sum(float(z["coarse_s"]) for z in fine),
              selection_total_s=sum(float(z["selection_s"]) for z in fine),
              fine_total_s=sum(float(z["fine_s"]) for z in fine)))
            raw.extend(dict(window=start,arm=a,**z) for z in track)
    return summary,raw,runtime


def plots(out,rows,trajectories,work):
    f=[q for q in rows if q["frame"]=="1350" and abs(float(q["u_m"]))<=.31]
    fig,ax=plt.subplots(1,2,figsize=(11,4.5),layout="constrained")
    for arm in ("C0","C1","C2","C3","C4","C5","RANDOM_25"):
        z=[q for q in f if q["arm"]==arm]
        coords=np.array([[float(q["u_m"]),float(q["objective"]),float(q["strong_translation_m"])] for q in z])
        ax[0].plot(coords[:,0],coords[:,1]-coords[2,1],marker=".",label=arm)
        ax[1].plot(coords[:,0],coords[:,2]*1000,marker=".",label=arm)
    ax[0].set(xlabel="Weak-axis position (m)",ylabel="Conditional NDT cost minus cost at 0 m",title="Frame 1350 conditional profiles")
    ax[1].set(xlabel="Weak-axis position (m)",ylabel="Strong position change vs full (mm)",title="Relative to the complete cloud")
    ax[0].legend(fontsize=7,ncol=2);ax[1].legend(fontsize=7,ncol=2)
    fig.savefig(out/"strong_condition_profiles.png",dpi=140)
    plt.close(fig)
    fig,ax=plt.subplots(2,2,figsize=(11,7),layout="constrained")
    for i,win in enumerate((1347,1467)):
        q=[r for r in trajectories if r["window"]==win and r["arm"]=="A"]
        native=np.array([pose(r)[:3,3] for r in q])
        for arm in list("ABCDEFG")+["E_S"]:
            a=[r for r in trajectories if r["window"]==win and r["arm"]==arm]
            if not a:continue
            pos=np.array([pose(r)[:3,3] for r in a])
            ax[i,0].plot(pos[:,0],pos[:,1],label=arm)
            ax[i,1].plot((pos[:,0]-native[:,0])*1000,label=arm)
        ax[i,0].set(xlabel="Map X (m)",ylabel="Map Y (m)",title=f"Actual causal replay, start frame {win}")
        ax[i,1].set(xlabel="Scan in window",ylabel="Map X difference from A (mm)")
        ax[i,1].legend(fontsize=7,ncol=4)
    fig.savefig(out/"causal_trajectories.png",dpi=140)
    plt.close(fig)
    p=work/"dev/f1350"
    xyz=np.loadtxt(p/"export.xyz").astype("<f4")
    with (out/"frame1350_complete_ndt_source.pcd").open("wb") as f:
        f.write((f"VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {len(xyz)}\n"
                 f"HEIGHT 1\nPOINTS {len(xyz)}\nDATA binary\n").encode())
        xyz.tofile(f)
    for name in ("C5","C5S"):
        shutil.copyfile(p/f"repair_cases.tsv.{name}:0.pcd",out/f"frame1350_{name}_retained.pcd")


def package(a):
    work=a.work;out=a.output
    sources=sorted((p.parent for label in ("dev","test","test_final") for p in (work/label).glob("f*/context.json")),
                   key=lambda p:int(p.name[1:]))
    frame_count=len(sources)
    assert frame_count==8,frame_count
    summary,tracks,runtime=active(work)
    write(out/"ACTIVE_LOCALIZATION_RESULTS.csv",summary)
    gzip_table(out/"CAUSAL_TRAJECTORIES.csv.gz",tracks)
    for file,new in (("conditional","CONDITIONAL_STRONG_SOLUTION_RESULTS"),("coupling","CROSS_SUBSPACE_COUPLING_RESULTS"),
                     ("coverage","CANDIDATE_COVERAGE_RESULTS"),("features","FEATURE_NECESSITY_ABLATION")):
        data=[r for directory in sources for r in records(directory/(file+".csv"))]
        write(out/(new+".csv"),data)
    feature=records(out/"FEATURE_NECESSITY_ABLATION.csv")
    cases={}
    for r in feature:
        arm=r["arm"]
        label=arm.rsplit("_",1)[0] if arm.endswith(("_10","_25","_50")) else arm
        cases.setdefault((r["frame"],label),[]).append(r)
    selected=[]
    for (frame,arm),candidates in cases.items():
        eligible=[r for r in candidates if r["passing"]==r["slots"]]
        best=min(eligible,key=lambda r:int(r["n_points"])) if eligible else None
        selected.append(dict(frame=frame,arm_family=arm,budgets=len(candidates),
             minimum_tested_count=best["n_points"] if best else "",passing=best["arm"] if best else "",
             scope="NORMS_OF_ORIGINAL_CONDITIONAL_SOLVER_RETURNED_POSES"))
    write(out/"MINIMUM_OBSERVATION_BUDGET.csv",selected)
    for prefix,new in (("fine","FINE_WEAK_DIRECTION_RESULTS"),("refinement","STRONG_WEAK_REFINEMENT_RESULTS"),
                      ("cross","FINE_CROSS_MODE_RESULTS")):
        write(out/(new+".csv"),[r for q in sorted((work/"fine").glob(prefix+"_[0-9]*.csv")) for r in records(q)])
    for name,source in (("ORDERING_REPAIR_RESULTS.csv","ordering_final.csv"),("DESKEW_SENSITIVITY.csv","deskew/DESKEW_SENSITIVITY.csv"),
                        ("FRAME1350_FINE_CORRESPONDENCES.csv","fine/fine_evidence_1350.csv"),("QUADRATIC_CONTROL.json","dev/quadratic_control.json"),
                        ("ROS1_TOPICS.txt","ros_topics.txt")):
        shutil.copyfile(work/source,out/name)
    re=work/"ros_actual_imu_bracket/track"
    actual=records(re/"trajectory.csv")
    sequential=records(work/"causal_1467/D/trajectory.csv")
    check=dict(ros_scans=len(actual),max_updates=max(int(r["updates"]) for r in actual),
               exact_sensor_header_matches=sum(x["stamp_ns"]==y["stamp_ns"] for x,y in zip(actual,sequential)),
               matrix_max_abs=float(np.max(abs(np.array([pose(r) for r in actual])-np.array([pose(r) for r in sequential])))),
               algorithm="REAL_CAUSAL_BACKEND_T3_D_ROS1_REPACKED_PUBLIC_SENSOR_MESSAGES",
               rviz_headless=True)
    assert check["ros_scans"]==24 and check["max_updates"]==1
    (out/"ROS1_REPLAY_RECEIPT.json").write_text(json.dumps(check,indent=2)+"\n")
    xyz=records(out/"CONDITIONAL_STRONG_SOLUTION_RESULTS.csv")
    write(out/"RUNTIME_BREAKDOWN.csv",runtime)
    write(out/"OFFLINE_PROFILE_TIMINGS.csv",[{k:q[k] for k in ("frame","arm","u_m","n_points","preparation_s","profile_s","native_calls")} for q in xyz])
    plots(out,xyz,tracks,work)
    payload=dict(task="P64-R3-Q11-R5-T3-STRONG-CONDITIONAL-PRESERVATION-AND-FINE-REFINEMENT",
         base="8427c9e3ea91240ce30453e4a9f3b13f1ce18762",holdout_frames=[1500,1620,1740,3720],
         development_frames=[0,1350,1370,1410],conditions=len(xyz),actual_causal_scans=len(tracks),
         absolute_positioning="NOT_RUN_UNVERIFIED_SENSOR_ANCHOR_AND_REFERENCE_ORIGIN",ros1=check,
         active_summary=summary,stable_workspace_touched=False)
    (out/"results.json").write_text(json.dumps(payload,indent=2)+"\n")
    with (out/"artifact_sha256.csv").open("w") as f:
        w=csv.writer(f,lineterminator="\n");w.writerow(("file","bytes","sha256"))
        for x in sorted(out.rglob("*")):
            if not x.is_file() or "__pycache__" in x.parts or x.name=="artifact_sha256.csv":continue
            b=x.read_bytes();w.writerow((x.relative_to(out),len(b),hashlib.sha256(b).hexdigest()))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("work",type=Path);p.add_argument("output",type=Path)
    package(p.parse_args())
