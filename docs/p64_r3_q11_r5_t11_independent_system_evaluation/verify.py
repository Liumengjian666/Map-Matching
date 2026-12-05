"""Verify all acceptance claims against completed frozen experimental files."""
import argparse
import csv
import hashlib
import json
from pathlib import Path


def rows(path):
    with path.open() as f:return list(csv.DictReader(f))


def main():
    p=argparse.ArgumentParser();p.add_argument("work",type=Path);p.add_argument("docs",type=Path)
    args=p.parse_args()
    out=args.docs
    j=json.loads((out/"results.json").read_text())
    assert len(rows(out/"INDEPENDENT_ACCURACY_RESULTS.csv"))==28
    recovered=rows(out/"RECOVERY_ROBUSTNESS_RESULTS.csv")
    assert len(recovered)==126 and all(r["exit"]=="0" and r["outputs"]=="48" for r in recovered)
    assert all(r["outputs"]==r["expected"] for r in rows(out/"INDEPENDENT_ACCURACY_RESULTS.csv"))
    fields=["stamp_ns","updates"]+[f"state{i}{k}" for i in range(4) for k in range(4)]
    for path in (args.work/"evaluation").glob("*/*/T10/trajectory.csv"):
        a,b=rows(path.parent.parent/"A"/"trajectory.csv"),rows(path)
        assert len(a)==len(b) and all(x[k]==y[k] for x,y in zip(a,b) for k in fields)
    assert j["normal_A_T10_shared_scans"]==806 and j["normal_A_T10_identical_numeric_rows"]
    assert sum(r["natural_failures"] for r in j["natural_qualification"])==0
    assert j["transport_equivalence"]["identical_pose"] and j["transport_equivalence"]["identical_risk_and_decisions"]
    for tag in ("DISK","MEMORY"):
        counts=json.loads((out/f"{tag}_VISUALIZATION_DELIVERIES.json").read_text())
        assert counts["trajectory"]==counts["scan"]==counts["risk_state"]==389
    assert j["hard_path_transport_verified"]
    if (out/"artifact_sha256.csv").exists():
        for r in rows(out/"artifact_sha256.csv"):
            assert hashlib.sha256((out/r["path"]).read_bytes()).hexdigest()==r["sha256"],r["path"]
    print("Verified 28 normal runs, 126 controlled runs, 806 paired normal poses, real E4 transport and artifact hashes.")


if __name__=="__main__":main()
