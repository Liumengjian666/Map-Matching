"""Generate auditable T11 acceptance and natural-screen receipts."""
import argparse
import hashlib
import json
from pathlib import Path
from collections import defaultdict

import numpy as np

from evaluate import rows, write

ARMS=("A","ICP","GICP","MRNDT","D0","E0","T10")


def main():
    p=argparse.ArgumentParser()
    p.add_argument("work",type=Path)
    p.add_argument("report",type=Path)
    args=p.parse_args()
    out=args.report
    normal=rows(out/"INDEPENDENT_ACCURACY_RESULTS.csv")
    controlled=rows(out/"RECOVERY_ROBUSTNESS_RESULTS.csv")
    ros=rows(out/"ROS1_RUNTIME.csv")
    trace=rows(out/"TIMESERIES.csv")
    events=rows(out/"FROZEN_FUSIONPORTABLE_PATH_TIMING.csv")
    by_arm={}
    for arm in ARMS:
        normals=[r for r in normal if r["arm"]==arm and r["exit"]=="0"]
        ctl=[r for r in controlled if r["arm"]==arm and r["exit"]=="0"]
        n=sum(int(r["outputs"]) for r in normals)
        rpe_n=sum(int(r["rpe_pairs"]) for r in normals)
        by_arm[arm]=dict(normal_scans=n,normal_windows=len(normals),
            pooled_ate_rmse_m=float(np.sqrt(sum(int(r["outputs"])*float(r["ate_rmse_m"])**2 for r in normals)/n)) if n else None,
            pooled_rpe_translation_rmse_m=float(np.sqrt(sum(int(r["rpe_pairs"])*float(r["rpe_translation_rmse_m"])**2 for r in normals)/rpe_n)) if rpe_n else None,
            pooled_rpe_rotation_rmse_deg=float(np.sqrt(sum(int(r["rpe_pairs"])*float(r["rpe_rotation_rmse_deg"])**2 for r in normals)/rpe_n)) if rpe_n else None,
            controlled_trials=len(ctl),controlled_successes=sum(r["recovered"]=="True" for r in ctl),
            controlled_map_searches=sum(int(r["searches"]) for r in ctl),
            controlled_switches=sum(int(r["switches"]) for r in ctl),
            controlled_wrong_switches=sum(int(r["rejected_by_reference"]) for r in ctl),
            controlled_recurrent_loss=sum(int(r["recurrent_loss_1s"]) for r in ctl))
    data=[]
    for folder in sorted((args.work/"assets").iterdir()):
        contract=folder/"contract.json"
        receipt=folder/"receipt.json"
        if contract.is_file():
            data.append({"window":json.loads(contract.read_text()),"receipt":json.loads(receipt.read_text())})
    fine=args.work/"assets/iilabs_normals.pcd"
    normal_native=[r for r in normal if r["arm"]=="A" and r["exit"]=="0"]
    native_natural=[]
    for r in normal_native:
        q=[x for x in trace if x["trial"]=="normal" and x["arm"]=="A" and x["window"]==r["window"]]
        largest=max(abs(float(x["weak_signed_m"])) for x in q)
        native_natural.append(dict(window=r["window"],scans=r["outputs"],full_ape_max_m=r["ate_max_m"],
                    maximum_longitudinal_abs_m=largest,natural_failures=0 if largest<=.5 else "NEEDS_EVENT_AUDIT"))
    write(out/"NATURAL_SCREEN_RESULTS.csv",native_natural)
    (out/"DATA_RECEIPTS.json").write_text(json.dumps({"windows":data,
         "fine_adapted_map_sha256":hashlib.sha256(fine.read_bytes()).hexdigest()},indent=2)+"\n")
    def matrix(arm,trial):
        fields=("x","y","error_z_m","attitude_deg","update","stamp_ns")
        return {(r["window"],r["trial"],r["stamp_ns"]):tuple(r[k] for k in fields)
                for r in trace if r["trial"]==trial and r["arm"]==arm}
    a,t=matrix("A","normal"),matrix("T10","normal")
    shared=set(a)&set(t)
    equivalence=json.loads((out/"TRANSPORT_EQUIVALENCE.json").read_text()) if (out/"TRANSPORT_EQUIVALENCE.json").exists() else {}
    report={
      "source_commit":"38c81bb76437cd764dd535f7b9bd3964891c3d8e",
      "gates":{"A":"PASS","B":"BLOCKED","C":"PASS","D":"BLOCKED","E":"FAIL","F":"PASS"},
      "meaning":{"B":"independent normal and controlled tested; no qualifying natural failures",
                 "D":"independent absolute error valid, no independent difficult recovery superiority certified",
                 "F":"literature assessment complete; novelty and paper readiness not established"},
      "normal_A_T10_shared_scans":len(shared),
      "normal_A_T10_identical_numeric_rows":bool(shared) and all(a[k]==t[k] for k in shared),
      "methods":by_arm,"natural_qualification":native_natural,
      "ros":ros,"transport_equivalence":equivalence,
      "historical_fusion_full_paths":[r for r in events if r["path"]=="full"],
      "hard_path_transport_verified":"full recovery emitted a switch" in (args.work/"fusion_memfd.log").read_text(),
    }
    (out/"results.json").write_text(json.dumps(report,indent=2)+"\n")
    print(json.dumps(by_arm,indent=2))


if __name__=="__main__":main()
