"""Evaluate frozen R4 on measured native reward peaks."""

import argparse
import csv
import json
from pathlib import Path
import sys

import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("root", "output", "legacy_core"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--natural1350", action="store_true")
    parser.add_argument("--random-seed", type=int, default=45101)
    args = parser.parse_args()
    r4 = next(Path(__file__).resolve().parent.parent.glob("p64_r3_q11_r4*"))
    sys.path[:0] = [str(r4), str(args.legacy_core)]
    from guided import choose
    from surface import Bank

    root, out = args.root, args.output
    if args.natural1350:
        frame, protocol, offsets = 1350, "N", (0.,-1.85)
        track = root/"full_stream/track/trajectory.csv"
        info = root/"full_stream/visible_geometry.csv"
        curve_path = root/"natural_weak_ndt.csv"
        scan = root/"natural_screen_scans/scan1350.pcd"
        tile_path = root/"natural_tiles"
    else:
        frame, protocol, offsets = 200, "R5", (.05,-1.0)
        track = root/"trajectory.csv"
        info = root/"pointplane/geometry.csv"
        curve_path = root/"weak_ndt.csv"
        scan = root/"controlled_input/R5/scan200.pcd"
        tile_path = root/"tiles"
    with track.open() as f:
        row = next(r for r in csv.DictReader(f) if int(r["frame"])==frame)
    with info.open() as f:
        geom = next(r for r in csv.DictReader(f)
                    if int(r["frame"])==frame and r.get("protocol","N")==protocol)
    with curve_path.open() as f:
        curve = [r for r in csv.DictReader(f) if int(r["frame"])==frame and r["protocol"]==protocol]
    pose = np.array([[float(row[f"state{i}{j}"]) for j in range(4)] for i in range(4)])
    axis = np.array(json.loads(geom["weak_map_axis"]))
    out.mkdir()
    np.savetxt(out/"pred.tsv", pose)
    np.savetxt(out/"axis.tsv", np.r_[pose[:3,:3].T@axis,0.,0.,0.])
    slots = []
    for mode, offset in enumerate(offsets):
        match = min(curve,key=lambda r:abs(float(r["offset_m"])-offset))
        candidate = pose.copy()
        candidate[:3,3] += axis*offset
        slots.append(np.r_[mode, offset, float(match["native_reward"]), int(match["associated"]),
                           candidate.ravel()])
    np.savetxt(out/"slots.tsv", slots)
    (out/"base.txt").write_text("0\n")
    tiles = sorted(tile_path.glob("*_035.npz"))
    if not tiles:
        raise ValueError(f"empty R4 cache: {tile_path}")
    choose(out, scan, Bank(tiles), "D5", audit=True, random_seed=args.random_seed)


if __name__ == "__main__":
    main()
