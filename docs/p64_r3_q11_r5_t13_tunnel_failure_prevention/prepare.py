#!/usr/bin/env python3
import argparse
import csv
import json
from pathlib import Path

import numpy as np

AUDIT = (181,192,199,200,210,220,221,222,223,224,230,240,244,250)
PROFILES = (199,210,220,221,222,223,224,230,240,244,250)


def main():
    p=argparse.ArgumentParser()
    p.add_argument("t12",type=Path)
    p.add_argument("out",type=Path)
    a=p.parse_args()
    a.out.mkdir(exist_ok=True)
    source=a.t12/"enwide_full_input_v2"
    lines=(source/"scans.tsv").read_text().splitlines()
    inp=a.out/"prefix"
    inp.mkdir(exist_ok=True)
    lines=lines[:351]
    for line in lines:
        _,name=line.split()
        link=inp/name
        if not link.exists():link.symlink_to((source/name).resolve())
    (inp/"scans.tsv").write_text("\n".join(lines)+"\n")
    last=int(lines[-1].split()[0])
    (inp/"imu.tsv").write_text("".join(x+"\n" for x in (source/"imu.tsv").read_text().splitlines() if int(x.split()[0])<=last))
    (inp/"anchor.tsv").write_bytes((source/"anchor.tsv").read_bytes())
    contract=json.loads((a.t12/"enwide_contract/survey_fit.json").read_text())
    axis=np.asarray(contract["r_Gs_M"]).T@np.asarray(contract["axis_Gs"])
    # Publish positions separately from the estimator, using T12's conditional map
    # transform. TUM requires quaternions, so identity is a display placeholder.
    reference = np.loadtxt(a.t12/"assets/gt-tunnel_d.csv")
    position = (reference[:, 1:4] - np.asarray(contract["t_Gs_M_m"])) @ np.asarray(contract["r_Gs_M"])
    orientation_placeholder = np.tile([0., 0., 0., 1.], (len(reference), 1))
    np.savetxt(a.out/"reference_conditional_visual_only.tum",
               np.column_stack([reference[:, 0], position, orientation_placeholder]))
    for map_name, location in [("raw","enwide_continuous"),("aux","enwide_survey_continuous")]:
        with (a.t12/location/"A/trajectory.csv").open() as f:
            rows=list(csv.DictReader(f))
        with (a.out/("profiles_"+map_name+".tsv")).open("w") as f:
            for idx in AUDIT:
                row=rows[idx];cloud=source/lines[idx].split()[1]
                pose=[row[f"ndt{i}{j}"] for i in range(4) for j in range(4)]
                print(idx,cloud,*pose,*axis,file=f)


if __name__=="__main__":
    main()
