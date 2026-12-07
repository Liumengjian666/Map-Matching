#!/usr/bin/env python3
"""Reuse the R1 fixtures and add twelve preselected common-state replay frames."""
import csv
from pathlib import Path
import sys

r1,t12,out=map(Path,sys.argv[1:])
frames=(221,222,249,257,329,346,361,373,586,815,838,839)
root=t12/"enwide_full_input_v2"
scans=(root/"scans.tsv").read_text().splitlines()
with (r1/"corrected/runs/M0_ENWIDE/trajectory.csv").open() as fp:
    rows=list(csv.DictReader(fp))
source=(r1/"fixed_frames.tsv").read_text().splitlines()
ids={line.split()[0] for line in source}
for i in frames:
    name=f"ENWIDE_{i}"
    if name in ids:
        continue
    stamp,scan=scans[i].split()
    assert int(stamp)==int(rows[i]["stamp_ns"])
    pose=[rows[i][f"pred{r}{c}"] for r in range(4) for c in range(4)]
    # Legacy fixture requires three placeholders; R2 derives its axis from map statistics.
    source.append(" ".join([name,str(t12/"enwide_survey_aided/target/map.pcd"),str(root/scan),*pose,"1","0","0"]))
out.write_text("\n".join(source)+"\n")
