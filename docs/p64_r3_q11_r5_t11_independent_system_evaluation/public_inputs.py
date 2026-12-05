"""Recover the frozen IILABS windows and convert them with the existing T10 contract."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
from time import perf_counter

import numpy as np
from scipy.spatial import cKDTree

HERE=Path(__file__).resolve().parent
T10=next(HERE.parent.glob("*t10_event*"))
sys.path.insert(0,str(T10))
import fetch_public_window as fetch
import natural_screen as contract

CONFIG=json.loads((HERE/"protocol.json").read_text())
LOOP=json.loads((HERE/"loop_supplement.json").read_text())


def write_fine(path):
    manifest=json.loads(contract.MANIFEST.read_text())
    prior=Path(manifest["map_file"])
    assert contract.sha(prior)==contract.MAP_SHA
    header,body=prior.read_bytes().split(b"DATA binary\n",1)
    assert b"FIELDS x y z\n" in header
    count=int(next(x.split()[1] for x in header.splitlines() if x.startswith(b"POINTS ")))
    xyz=np.frombuffer(body,dtype="<f4",count=count*3).reshape(count,3)
    tree=cKDTree(xyz)
    packed=np.zeros((count,8),dtype="<f4")
    packed[:,:3]=xyz
    # Sensor adaptation only. Normals estimated from the available 15 cm prior
    # using a frozen support radius; no synthetic densification or query-derived points.
    for i,near in enumerate(tree.query_ball_point(xyz,.36)):
        if len(near)<7:continue
        neighborhood=xyz[near].astype(float)
        neighborhood-=neighborhood.mean(0)
        values,vectors=np.linalg.eigh(neighborhood.T@neighborhood/len(near))
        if values[1] <= 0 or values[0]/values[1]>.15:continue
        packed[i,3]=1.
        packed[i,4:7]=vectors[:,0]
    field=("VERSION .7\nFIELDS x y z intensity normal_x normal_y normal_z curvature\n"
           "SIZE 4 4 4 4 4 4 4 4\nTYPE F F F F F F F F\nCOUNT 1 1 1 1 1 1 1 1\n"
           f"WIDTH {count}\nHEIGHT 1\nPOINTS {count}\nDATA binary\n")
    path.write_bytes(field.encode()+packed.tobytes())
    return int(packed[:,3].sum()),count


def prepare(name,work):
    if name=="loop_independent":
        window={key:LOOP[key] for key in ("start","end")}
        fetch.URL=LOOP["source_url"]
        fetch.SIZE=LOOP["source_total_bytes"]
        contract.REFERENCE=work/"loop_reference.bag"
        contract.REF_SHA=LOOP["reference_sha256"]
    else:
        window=CONFIG["windows"][name]
    fetch.START=contract.START=window["start"]
    fetch.END=contract.END=window["end"]
    fetch.MAX_FETCH=290_000_000
    folder=work/name
    folder.mkdir(parents=True,exist_ok=True)
    bag=folder/"natural_qualification.bag"
    if not (folder/"receipt.json").is_file():
        sys.argv=[sys.argv[0],str(folder)]
        fetch.main()
    manifest=json.loads(contract.MANIFEST.read_text())
    assert contract.sha(Path(manifest["map_file"]))==contract.MAP_SHA
    lookup=contract.pose_interpolator(manifest)
    if not (folder/"full/scans.tsv").is_file():
        contract.prepare(bag,folder/"full",lookup)
    full=folder/"full"
    scan_rows=(full/"scans.tsv").read_text().splitlines()
    follow=folder/"controlled"
    follow.mkdir(exist_ok=True)
    (follow/"anchor.tsv").write_bytes((full/"anchor.tsv").read_bytes())
    chosen=scan_rows[:CONFIG["controlled_frames"]]
    (follow/"scans.tsv").write_text("\n".join(chosen)+"\n")
    for line in chosen:
        filename=line.split()[1]
        link=follow/filename
        if not link.exists():link.symlink_to(full/filename)
    last=int(chosen[-1].split()[0])
    (follow/"imu.tsv").write_text("".join(line+"\n" for line in (full/"imu.tsv").read_text().splitlines()
                                        if int(line.split()[0])<=last))
    reference=folder/"reference.tsv"
    with reference.open("w") as f:
        for item in scan_rows:
            ns=int(item.split()[0])
            pose,bracket=lookup(ns)
            print(ns,bracket,*pose.ravel(),file=f)
    result={"window":name,"planned":window,"frames":len(scan_rows),
            "map_sha256":contract.MAP_SHA,"reference_sha256":contract.REF_SHA,
            "reference_rows_sha256":hashlib.sha256(reference.read_bytes()).hexdigest()}
    (folder/"contract.json").write_text(json.dumps(result,indent=2)+"\n")


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("part",choices=[*CONFIG["windows"],"loop_independent","fine"])
    parser.add_argument("assets",type=Path)
    args=parser.parse_args()
    if args.part=="fine":
        args.assets.mkdir(parents=True,exist_ok=True)
        t=perf_counter()
        valid,count=write_fine(args.assets/"iilabs_normals.pcd")
        print(f"{valid}/{count} valid normals in {perf_counter()-t:.3f} seconds")
    else:prepare(args.part,args.assets)


if __name__=="__main__":main()
