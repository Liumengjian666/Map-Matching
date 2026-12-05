"""Inventory the exact publishable T6 artifacts, excluding Python bytecode."""
import csv
import hashlib
from pathlib import Path
import sys

d=Path(sys.argv[1])
manifest=d/"artifact_sha256.csv"
paths=sorted(p for p in d.rglob("*") if p.is_file() and p!=manifest and "__pycache__" not in p.parts)
with manifest.open("w",newline="") as output:
    writer=csv.writer(output,lineterminator="\n")
    writer.writerow(["path","bytes","sha256"])
    for p in paths:
        data=p.read_bytes()
        writer.writerow([p.relative_to(d).as_posix(),len(data),hashlib.sha256(data).hexdigest()])
