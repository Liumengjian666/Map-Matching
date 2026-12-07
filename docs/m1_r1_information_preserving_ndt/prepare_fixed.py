#!/usr/bin/env python3
"""Freeze actual frame IDs and causal seed transforms before executing selectors."""
import csv
import json
from pathlib import Path
import sys

root = Path(sys.argv[1])
work = Path(sys.argv[2])
t11 = root/"p64_r3_q11_r5_t11_ws/run"
t12 = root/"p64_r3_q11_r5_t12_ws/run"
t13 = root/"p64_r3_q11_r5_t13_ws/run"
fusion = root/"p64_r3_q11_r5_ws/run/t3_strong_fine/window_1347"
def rows(path):
    with path.open() as f:
        return list(csv.DictReader(f))

survey = json.loads((t12/"enwide_contract/survey_fit.json").read_text())
longitudinal = [sum(survey["r_Gs_M"][j][i]*survey["axis_Gs"][j] for j in range(3)) for i in range(3)]
def pack(tag, indices, source, map_path, trajectory, axis):
    files = (source/"scans.tsv").read_text().splitlines()
    track = rows(trajectory)
    for i in indices:
        seed = track[i]
        stamp, filename = files[i].split()
        assert int(seed["stamp_ns"]) == int(stamp)
        pose = [seed[f"pred{r}{c}"] for r in range(4) for c in range(4)]
        print(f"{tag}_{i}", map_path, source/filename, *pose, *axis)

pack("ENWIDE", (199,221,223,244), t12/"enwide_full_input_v2",
     t12/"enwide_survey_aided/target/map.pcd",
     t12/"enwide_survey_continuous/A/trajectory.csv", longitudinal)
for area, indices in {"west":(30,130),"east":(30,),"turn":(30,)}.items():
    pack(area, indices, t11/"assets"/area/"full", t13/"iilabs_map/map.pcd",
         work/"runs"/f"M0_{area}"/"trajectory.csv", [1.,0.,0.])
pack("FUSION", (3,12), fusion, t13/"fusion_map/map.pcd",
     work/"runs/M0_FUSION/trajectory.csv", [1.,0.,0.])
