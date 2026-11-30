"""Archive large evidence verbatim in gzip, alongside quick inspection CSVs."""
import csv
import gzip
from pathlib import Path
import sys

from model import rows,write

p=Path(sys.argv[1])
for stem, predicate in (
    ("CANDIDATE_RANKING_COMPARISON",lambda r:not r.get("rank") or int(r["rank"])<=3),
    ("CAUSAL_TRAJECTORIES",lambda r:r["case"]!="Hilti1093")):
    f=p/f"{stem}.csv"
    content=f.read_bytes()
    with (p/f"{stem}_ALL.csv.gz").open("wb") as gz:
        with gzip.GzipFile(fileobj=gz,mode="wb",mtime=0,filename="") as stream:
            stream.write(content)
    write(f,[r for r in rows(f) if predicate(r)])
