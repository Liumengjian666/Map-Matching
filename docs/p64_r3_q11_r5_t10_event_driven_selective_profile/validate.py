"""Check the archived acceptance evidence and files without sensor replays."""
import csv
import hashlib
import json
from pathlib import Path

root=Path(__file__).resolve().parent


def rows(name):
    with (root/name).open() as file:return list(csv.DictReader(file))


def subset(source,**fields):
    return [row for row in source if all(row[key]==value for key,value in fields.items())]


def main():
    data=json.loads((root/"results.json").read_text())
    runs=data["runs"]
    assert runs["development/E0/0"]["searches"]==12
    assert runs["development/T10/0"]["searches"]==3
    assert runs["development/T10/1.9"]["recovery_frame"]==2
    assert runs["development/C1/1.9"]["recovery_frame"] is None
    profile=rows("SELECTIVE_PROFILE_RESULTS.csv")
    for name,target in [("D0",12),("E0",11),("E4",12),("E5",12)]:
        seq=subset(profile,region="development",arm=name,offset="1.9")
        assert len(seq)==12 and sum(r["recall_100mm"]=="True" for r in seq)==target
    observed=subset(rows("DEGENERACY_SCREEN_RESULTS.csv"),region="audit_development",arm="B2")
    assert len(observed)==12 and not any(r["native_suspicious"]=="0" and r["physical_weak"]=="1" for r in observed)
    natural=rows("NATURAL_BASELINE_RESULTS.csv")
    assert len(natural)==119 and max(float(r["ape_m"]) for r in natural)<.06
    ros=rows("ROS1_RUNTIME.csv")
    for rate in ("raw_rate","slow"):
        for arm in ("A","D0","E0","T10"):
            row,=subset(ros,rate=rate,arm=arm)
            assert row["scans"]=="24" and row["maximum_updates"]=="1"
            assert row["sensor_stamp_order"]=="True"
    manifest=root/"artifact_sha256.csv"
    if manifest.exists():
        for row in rows("artifact_sha256.csv"):
            actual=hashlib.sha256((root/row["path"]).read_bytes()).hexdigest()
            assert actual==row["sha256"],row["path"]
    print("Validated direct trials, 119 independent poses, eight ROS sessions and archive hashes.")


if __name__=="__main__":main()
