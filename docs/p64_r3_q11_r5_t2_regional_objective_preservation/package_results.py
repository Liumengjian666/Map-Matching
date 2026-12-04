"""Package published T2 evidence without copying the original sensor archives."""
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

from fixture import records,write


REGIONAL_FILES=("REPRESENTATIVE_POINT_RESULTS","REGIONAL_OBJECTIVE_APPROXIMATION",
                "ASSOCIATION_SWITCH_RESULTS","HELDOUT_POSE_RESULTS",
                "MULTIRESOLUTION_CANDIDATE_RESULTS","NATIVE_REMATCH_RESULTS","RUNTIME_BREAKDOWN")


def gz_csv(path, data):
    with path.open("wb") as file:
        with gzip.GzipFile(filename="",fileobj=file,mode="wb",mtime=0) as gz:
            with io.TextIOWrapper(gz,encoding="utf-8",newline="") as text:
                w=csv.DictWriter(text,fieldnames=list(data[0]),lineterminator="\n")
                w.writeheader()
                w.writerows(data)


def summary(held):
    grouped={}
    for row in held:
        key=tuple(row[name] for name in ("frame","arm","partition","association"))
        grouped.setdefault(key,[]).append(row)
    result=[]
    for (frame,arm,part,assoc),group in grouped.items():
        result.append(dict(frame=frame,arm=arm,partition=part,association=assoc,poses=len(group),
            max_cost_error=max(float(r["error_cost"]) for r in group),
            median_cost_error=np.median([float(r["error_cost"]) for r in group]),
            max_gradient_error=max(float(r["error_grad_l2"]) for r in group),
            max_hessian_error=max(float(r["error_hessian_fro"]) for r in group),
            worst_generalized_curvature=min(float(r["proxy_worst"]) for r in group)))
    return result


def budget(rows):
    grouped={}
    for row in rows:
        key=tuple(row[name] for name in ("frame","arm"))
        grouped.setdefault(key,[]).append(row)
    out=[]
    for (frame,arm),group in grouped.items():
        valid=[r for r in group if int(r["converged"]) and float(r["native_translation_change_m"])<=.02
               and float(r["rotation_change_deg"])<=.2]
        out.append(dict(frame=frame,arm=arm,initial_count=len(group),passing_initial_count=len(valid),
            all_initials_pass=len(valid)==len(group),
            max_position_change_m=max(float(r["native_translation_change_m"]) for r in group),
            max_rot_change_deg=max(float(r["rotation_change_deg"]) for r in group)))
    return out


def figure(work, out):
    case=work/"development_final/f1350"
    values=records(case/"OBJECTIVE_CURVES.csv")
    write(out/"FRAME1350_OBJECTIVE_CURVES.csv",values)
    coords=np.loadtxt(case/"native.xyz")
    arms=("W3_EXACT_COST_G_B_A","W4_EXACT_REGIONAL_COST_G_B_A")
    common_log_weights=np.concatenate([np.log10(np.load(case/f"{arm}_support.npz")["weights"]) for arm in arms])
    fig,ax=plt.subplots(2,2,figsize=(11,7),layout="constrained")
    for i,arm in enumerate(arms):
        a=np.load(case/f"{arm}_support.npz")
        point=a["xyz"]
        w=a["weights"]
        panel=ax[0,i]
        panel.scatter(coords[:,0],coords[:,1],c="#ddd",s=.25)
        s=panel.scatter(point[:,0],point[:,1],c=np.log10(w),cmap="viridis",s=11,vmin=common_log_weights.min(),vmax=common_log_weights.max())
        panel.set(xlim=(-18,18),ylim=(-10,10),aspect="equal",xlabel="Lidar x (m)",ylabel="Lidar y (m)",
                  title=f"{['Single pose','Regional joint'][i]} — {len(w)} points")
        fig.colorbar(s,ax=panel,shrink=.74,label="log10 normalized weight")
        cloud=out/f"frame1350_{arm}.pcd"
        with cloud.open("w") as f:
            f.write(f"VERSION .7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n"
                    f"WIDTH {len(w)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(w)}\nDATA ascii\n")
            np.savetxt(f,np.c_[point,w],fmt="%.8g")
    for group,panel in ((False,ax[1,0]),(True,ax[1,1])):
        labels=sorted({r["arm"] for r in values if r["arm"].startswith("M")==group})
        for label in labels:
            datum=np.array([(float(r["offset_m"]),float(r["objective"])) for r in values if r["arm"]==label])
            if group:
                y=datum[:,1]/abs(datum[:,1].min())
            else:
                y=datum[:,1]
            panel.plot(datum[:,0],y,label=label.replace("_EXACT",""),lw=1.15)
        for peak in (-1.85,0.):
            panel.axvline(peak,color="#777",ls=":",lw=.8)
        panel.set(xlabel="Weak-axis position relative to the native pose (m)",ylabel="Cost / same curve scale" if group else "Mean negative reward")
        panel.legend(fontsize=6)
    fig.savefig(out/"frame1350_support_and_objectives.png",dpi=145)


def package(args):
    out=args.output
    work=args.work
    batches=[work/n for n in ("development_final","heldout_a","heldout_b")]
    files=sorted((path for b in batches for path in b.glob("f*/REPRESENTATIVE_POINT_RESULTS.csv")),
                 key=lambda p:int(p.parent.name[1:]))
    if len(files)!=10:
        raise ValueError(f"expected all 10 predeclared frames; have {len(files)}")
    take=lambda name:[row for fn in files for row in records(fn.parent/(name+".csv"))]
    for name in REGIONAL_FILES:
        data=take(name)
        if name=="HELDOUT_POSE_RESULTS":
            gz_csv(out/"heldout_pose_samples.csv.gz",data)
            data=summary(data)
        write(out/(name+".csv"),data)
    native=take("NATIVE_REMATCH_RESULTS")
    reps=take("REPRESENTATIVE_POINT_RESULTS")
    used={(v["frame"],v["arm"]):v["points"] for v in reps}
    recorded=budget(native)
    for row in recorded:
        row["retained"]=used.get((row["frame"],row["arm"]),"")
    write(out/"BUDGET_TRIALS.csv",recorded)
    groups={}
    for row in recorded:
        arm=row["arm"]
        family=arm
        if arm.endswith(("_32","_64","_128","_256","_512","_25","_50")):
            family=arm.rsplit("_",1)[0]
        groups.setdefault((row["frame"],family),[]).append(row)
    minima=[]
    for (frame,family),tested in groups.items():
        feasible=[v for v in tested if v["all_initials_pass"] and v["retained"]!=""]
        best=min(feasible,key=lambda v:int(v["retained"])) if feasible else None
        minima.append(dict(frame=frame,method=family,available_budgets=len(tested),
            smallest_tested_passing_count=best["retained"] if best else "",
            passing_arm=best["arm"] if best else "",
            status="PASS_WITHIN_TESTED_BUDGET" if best else "NO_PASS_OR_GRID_ONLY"))
    write(out/"MINIMUM_OBSERVATION_BUDGET.csv",minima)

    coverage=take("MULTIRESOLUTION_CANDIDATE_RESULTS")
    summed={}
    for r in coverage:
        case=("DEVELOPMENT" if int(r["frame"])<2000 else "HELDOUT",r["arm"])
        x=summed.setdefault(case,[0,0])
        x[0]+=int(r["coverage_0p25_m"])
        x[1]+=int(r["native_modes_total"])
    write(out/"CANDIDATE_COVERAGE_SUMMARY.csv",[dict(partition=k[0],arm=k[1],covered=v[0],total=v[1]) for k,v in summed.items()])
    for names in (("equivalence","WEIGHTED_NDT_EQUIVALENCE.csv"),("equivalence","NONUNIFORM_score.csv"),
                  ("equivalence","NONUNIFORM_scalar.csv"),("pipeline","PIPELINE_WALL_CLOCK.csv"),
                  ("deskew","DESKEW_SENSITIVITY.csv"),("reference_frame","REFERENCE_FRAME_HYPOTHESES.csv")):
        shutil.copyfile(work.joinpath(*names),out/names[-1])
    for filename in ("NATIVE_ASSOCIATION_COUNTS.csv","EQUAL_ACTUAL_SUPPORT.csv"):
        shutil.copyfile(work/filename,out/filename)
    report=[r for f in sorted((work/"fine").glob("FINE_REFINEMENT_RESULTS_*.csv")) for r in records(f)]
    write(out/"FINE_REFINEMENT_RESULTS.csv",report)
    selected=[r for r in report if r["admitted_r4"]=="True"]
    write(out/"ACTIVE_LOCALIZATION_RESULTS.csv",[
        dict(arm="FROZEN_R5_NDT_IMU_UKF",status="INHERITED_REAL_REPLAY",scans=5723,reason="Verified previous continuous estimates"),
        dict(arm="T2_REGIONAL_WEIGHTED",status="NOT_RUN",scans=0,reason="Sparse rematch and coarse candidate gate not met"),
        dict(arm="R4_REFINEMENT_FIXED_T2_BANKS",status="RAN_FIXED_SCANS_ONLY",scans=0,reason="Offline pose outputs; zero filter submissions by design")])
    figure(work,out)
    fine_event=work/"fine/f1350_0.0_NATIVE_MODES_DIAGNOSTIC"
    pairs=records(fine_event/"pairwise.csv")
    write(out/"FRAME1350_R4_NATIVE_PEAK_COMPARISONS.csv",pairs)
    matching=records(fine_event/"matches.csv")
    rng=np.random.default_rng(71201)
    order=np.sort(rng.choice(len(matching),min(len(matching),800),replace=False))
    write(out/"FRAME1350_FINE_CORRESPONDENCE_SAMPLE.csv",[matching[i] for i in order])
    sensor=work/"sensor_audit"
    if (sensor/"stream_result.json").exists():
        shutil.copyfile(sensor/"stream_result.json",out/"sensor_stream_result.json")
    shutil.copyfile(work/"archive_audit.json",out/"archive_member_audit.json")
    for name in ("TIME_DISCONTINUITY_RAW.csv","TIMING_PAIR_OFFSET_DIAGNOSTIC.csv"):
        if (work/name).exists():
            shutil.copyfile(work/name,out/name)
    stamps=records(sensor/"scan_time.csv")
    gz_csv(out/"scan_time_audit.csv.gz",stamps)
    status={}
    for r in stamps:
        status[r["status"]]=status.get(r["status"],0)+1
    result=dict(task="P64-R3-Q11-R5-T2-MULTIRESOLUTION-REGIONAL-OBJECTIVE-PRESERVATION",
        baseline="4b7e78bb88e58ee4e1752fcaaf9093c6d4811f4d",
        real_frame_count=len(files),rematches=len(native),native_pose_contract="RELATIVE_ONLY",
        sensor_scans_scanned=len(stamps),sensor_status=status,
        complete_sensor_parser_verified=(sensor/"stream_result.json").exists(),
        fine_rows=len(report),fine_admitted_offline=len(selected),online="NOT_RUN",
        gates=dict(A="PASS_WEIGHTED_NATIVE_EQUIVALENCE",B="PASS_FINITE_POSE_REPRESENTATION",
                   C="PARTIAL_HELDOUT_OBJECTIVE_RETAINED_REMATCH_NOT_STABLE",
                   D="FAIL_SPARSE_COARSE_POSE_RETENTION",
                   E="OFFLINE_R4_RAN_ON_DEVELOPMENT_AND_HELDOUT_ONLINE_NOT_RUN"),
        candidate_coverage={f"{p}:{a}":v for (p,a),v in summed.items()})
    (out/"results.json").write_text(json.dumps(result,indent=2)+"\n")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("work",type=Path)
    p.add_argument("output",type=Path)
    package(p.parse_args())
