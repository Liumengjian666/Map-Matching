"""Derive paired statistics, optimization boundary and runtime tables."""
import argparse
from collections import defaultdict
import gzip
import json
from pathlib import Path
from statistics import median

import numpy as np

from independent import rows, write


def stat(values):
    a=np.asarray(values)
    return dict(median=float(np.median(a)),rmse=float(np.sqrt(np.mean(a*a))),
                p95=float(np.percentile(a,95)),max=float(np.max(a)))


def compare(directory):
    all_rows=rows(directory/"INDEPENDENT_ACCURACY_RESULTS.csv")
    chosen=[r for r in all_rows if r["block"]=="FIXED_NEW_FRAME" and float(r["lateral_seed_m"])==0.]
    metrics=("weak_abs_m","strong_m","position_m","attitude_deg")
    arms=sorted({r["method"] for r in chosen})
    ablation=[]
    provisional={}
    for bound in (.12,.30):
        for region in ("ALL","W1","W2","W3"):
            sample=[r for r in chosen if float(r["bound_m"])==bound and (region=="ALL" or r["region"]==region)]
            direct={(r["region"],r["frame"],r["weak_seed_m"]):r for r in sample if r["method"]=="A0_COARSE"}
            for arm in arms:
                cases=[r for r in sample if r["method"]==arm]
                per_frame=defaultdict(list)
                for r in cases:
                    per_frame[r["region"],r["frame"]].append(float(r["weak_abs_m"]))
                if not per_frame:
                    continue
                paired=np.array([float(r["weak_abs_m"])-float(direct[r["region"],r["frame"],r["weak_seed_m"]]["weak_abs_m"]) for r in cases])
                result=dict(method=arm,region=region,bound_m=bound,frames=len(per_frame),paired_trials=len(cases),
                            weak_frame_median_m=float(median([median(v) for v in per_frame.values()])),
                            absolute_pair_improve=int(np.sum(paired<-1.e-6)),absolute_pair_worsen=int(np.sum(paired>1.e-6)),
                            paired_median_change_m=float(median(paired)),
                            boundary_hits=sum(r["boundary"]=="True" for r in cases),
                            guard_rejections=sum(r["accepted"]=="False" for r in cases),
                            fine_fraction=np.mean([int(r["fine_points"])/int(r["selected_points"]) for r in cases]),
                            fine_prequery_fraction=np.mean([int(r["fine_prequery_points"])/int(r["source_points"]) for r in cases]))
                for key in metrics:
                    result.update({f"{key}_{k}":val for k,val in stat([float(r[key]) for r in cases]).items()})
                ablation.append(result)
                if bound==.12:
                    provisional[arm,region]=result
    write(directory/"ADAPTIVE_RESOLUTION_ABLATION.csv",ablation)
    fields=("region","frame","block","method","weak_seed_m","lateral_seed_m","yaw_seed_deg","bound_m","step","attempted","first",
            "accepted","boundary","common_support","before","after","final_cost","gradient","initial_H","changed_surfaces",
            "weak_abs_m","strong_m","repair_evaluated")
    write(directory/"OPTIMIZATION_BOUNDARY_RESULTS.csv",[{k:r.get(k,"") for k in fields} for r in all_rows])
    probes=("coarse_query_s","fine_query_s","information_s","selection_s","solve_s","map_index_build_s")
    chrono=[]
    for bound in (.12,.30):
        for arm in arms:
            work=[r for r in all_rows if r["method"]==arm and float(r["bound_m"])==bound]
            for phase in probes:
                v=stat([float(r[phase])*1000 for r in work])
                chrono.append(dict(suite="IILABS_SHARED_WARM_INDEX",method=arm,bound=bound,window="",injection="",stage=phase,
                                   count=len(work),median_ms=v["median"],p95_ms=v["p95"],max_ms=v["max"]))
    for r in rows(directory/"ACTIVE_LOCALIZATION_RESULTS.csv"):
        chrono.append(dict(suite="FUSIONPORTABLE_CAUSAL",method=r["arm"],bound="",window=r["window"],injection=r["perturbation_m"],
                           stage="SCAN_END_TO_END",count=int(r["frames"])-int(r["warmup"]),median_ms=r["median_ms"],
                           p95_ms=r["p95_ms"],max_ms=r["maximum_ms"]))
    write(directory/"RUNTIME_BREAKDOWN.csv",chrono)
    base=min([provisional[m,"ALL"] for m in arms if m.startswith(("A0_","A1_","A2_"))],key=lambda r:r["weak_frame_median_m"])
    tested=provisional["A5_ADAPTIVE","ALL"]
    relative=(base["weak_frame_median_m"]-tested["weak_frame_median_m"])/base["weak_frame_median_m"]
    region_wins=sum(provisional["A5_ADAPTIVE",g]["weak_frame_median_m"]<provisional[base["method"],g]["weak_frame_median_m"] for g in ("W1","W2","W3"))
    gate_b=(relative>=.10 and region_wins>=2 and tested["weak_abs_m_rmse"]<=base["weak_abs_m_rmse"]
            and tested["weak_abs_m_p95"]<=base["weak_abs_m_p95"] and tested["weak_abs_m_max"]<=base["weak_abs_m_max"])
    reference=rows(directory/"INDEPENDENT_REFERENCE_MANIFEST.csv")
    result=dict(base=base["method"],base_weak_frame_median_m=base["weak_frame_median_m"],adaptive_weak_frame_median_m=tested["weak_frame_median_m"],
                relative_median_improvement=relative,regions_better=region_wins,gate_b=bool(gate_b),
                gate_c="DEVELOPMENT_PROXY_ONLY_SHARED_WITH_COARSE",gate_d="DIRECTIONAL_CONTROLS_ONLY",
                heldout=len([r for r in reference if r.get("block")=="FIXED_NEW_FRAME" and r["status"]=="QUALIFIED"]),
                local_repair="REUSED_SAMPLES",fusionportable_absolute="NOT_QUALIFIED",
                causal_runs=len(rows(directory/"ACTIVE_LOCALIZATION_RESULTS.csv")))
    (directory/"results.json").write_text(json.dumps(result,indent=2)+"\n")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("directory",type=Path)
    compare(p.parse_args().directory)
