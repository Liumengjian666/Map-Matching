#!/usr/bin/env python3
"""Pair pre-existing TunnelS map points with their original, measured ranges."""
import argparse
import json
from pathlib import Path
import struct
import sys

import numpy as np


def pcd(path):
    with path.open("rb") as stream:
        for line in stream:
            if line.startswith(b"FIELDS "):
                fields = len(line.split())-1
            if line.startswith(b"POINTS "):
                count = int(line.split()[1])
            if line.startswith(b"DATA"):
                if line.strip() != b"DATA binary":
                    raise ValueError(f"unsupported input {path}")
                return np.memmap(path, dtype="<f4", mode="r", offset=stream.tell(), shape=(count, fields))
    raise ValueError(path)


def pack(stream, rows):
    stream.write(struct.pack("<I", len(rows)))
    np.asarray(rows, dtype="<f4").tofile(stream)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("assets", type=Path)
    parser.add_argument("m3_work", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    root, out = args.assets, args.output
    out.mkdir(parents=True, exist_ok=True)
    t12 = root / "p64_r3_q11_r5_t12_ws/run"
    t13 = root / "p64_r3_q11_r5_t13_ws/run"
    docs = t12.parent / "docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation"
    sys.path.insert(0, str(docs))
    import rosbag
    from survey_georeference import load_mapping_poses, unpack_points

    # Fixed ROI declared from historical nominal poses, with a generous margin.
    # Filtering is by whole 0.5 m map voxels, so retained boundary cells are complete.
    lo = np.array([-8., -27., -8.])
    hi = np.array([46., 16., 8.])
    times = load_mapping_poses(t12 / "map_full/odom.bag")[:, 0]
    batches = sorted((t12 / "enwide_survey_aided/georeferenced_batches").glob("*.pcd"))
    batch_id, count, offset = 0, 0, 0
    batch = pcd(batches[batch_id])
    used_scans, written = 0, 0
    log = []
    with rosbag.Bag(str(t12/"assets/tunnel_s.bag")) as source, (out/"ENWIDE.bin").open("wb") as whole, \
            (out/"ENWIDE_A.bin").open("wb") as group_a, (out/"ENWIDE_B.bin").open("wb") as group_b:
        for n, (_, message, _) in enumerate(source.read_messages(topics=["/ouster/points"])):
            stamp = message.header.stamp.to_sec()
            if stamp+.10 < times[0] or stamp > times[-1]:
                continue
            raw, _ = unpack_points(message)
            current = batch[offset:offset+len(raw)]
            if len(current)!=len(raw) or not np.array_equal(current[:, 3], raw[:, 3]):
                raise RuntimeError(f"original return identity failed at mapping scan {n}")
            offset += len(raw)
            count += 1
            used_scans += 1
            valid = ((current[:, :3]>=lo) & (current[:, :3]<hi)).all(axis=1)
            ranges = np.linalg.norm(raw[valid, :3], axis=1)
            keep = (ranges>=.5)&(ranges<=100.)
            rows = np.column_stack([current[valid, :3][keep], ranges[keep]])
            if len(rows):
                pack(whole, rows)
                written += len(rows)
                if batch_id % 4 == 0:
                    pack(group_a, rows)
                if batch_id % 4 == 2:
                    pack(group_b, rows)
            if count==80 or offset==len(batch):
                if offset!=len(batch):
                    raise RuntimeError(f"mapping batch size mismatch at scan {n}")
                if len(batch) and batches[batch_id].stem!="tail" and int(batches[batch_id].stem)!=n:
                    raise RuntimeError(f"mapping batch scan index differs: {n}")
                log.append(dict(batch=batches[batch_id].name, scanned_points=offset,
                                scans=count, end_ros_scan_index=n))
                batch_id += 1
                count, offset = 0, 0
                if batch_id<len(batches):
                    batch=pcd(batches[batch_id])
    if len(log)!=len(batches):
        raise RuntimeError("mapping batches were incomplete")
    for tag, path in {
        "FUSION1350": args.m3_work/"run/fixtures/fusion1350_RAW.pcd",
        "FUSION4215": args.m3_work/"run/fixtures/fusion4215_RAW.pcd",
        "IILABS_turn30": t13/"iilabs_map/map.pcd",
        "HISTORY": args.m3_work/"run/fixtures/legacy_target.pcd",
    }.items():
        points=pcd(path)
        with (out/f"{tag}.bin").open("wb") as file:
            for start in range(0,len(points),300000):
                xyz=points[start:start+300000,:3]
                pack(file,np.column_stack([xyz,np.ones(len(xyz))]))
    result = {"scans": used_scans, "in_roi_returns": written, "bounds_min": lo.tolist(),
              "bounds_max": hi.tolist(), "batches": log, "point_identity": "per-scan count, preserved PCD order and raw intensity",
              "merged_map_weighting": "equal, sensor ranges unavailable"}
    (out/"association.json").write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps({k:v for k,v in result.items() if k!="batches"}),flush=True)


if __name__=="__main__":
    main()
