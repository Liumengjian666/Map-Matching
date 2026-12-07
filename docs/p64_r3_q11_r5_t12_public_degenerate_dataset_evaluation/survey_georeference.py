#!/usr/bin/env python3
"""Build an independent survey-aided map using only TunnelS controls and observations."""
import argparse
import json
from pathlib import Path

import numpy as np
import rosbag
from scipy.spatial.transform import Rotation, Slerp

from evaluate_enwide import matched, summarize
from prepare_enwide_full import unpack_points, merge_map
from prepare_enwide_smoke import pcd


def load_mapping_poses(path):
    with rosbag.Bag(str(path)) as bag:
        rows = []
        for _, msg, _ in bag.read_messages(topics=["/Odometry"]):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            rows.append([msg.header.stamp.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w])
    return np.asarray(rows)


def build(args):
    contract = json.loads(args.fit.read_text())
    r, shift = np.asarray(contract["r_Gs_M"]), np.asarray(contract["t_Gs_M_m"])
    axis = np.asarray(contract["axis_Gs"])
    poses = load_mapping_poses(args.odom)
    timestamps = poses[:, 0]
    rotation = Rotation.from_quat(poses[:, 4:])
    lever = np.array([-.006253, .011775, .10825])
    prism = (poses[:, 1:4] + rotation.apply(lever)) @ r.T + shift
    reference = np.loadtxt(args.reference)
    valid, goal = matched(timestamps, reference, .15)
    train = valid & (np.floor((timestamps - timestamps[0]) / 12).astype(int) % 2 == 0)
    holdout = valid & ~train
    residual = (goal - prism) @ r
    bias = np.column_stack([np.interp(timestamps, timestamps[train], v[train])
                            for v in residual.T])
    translation = poses[:, 1:4] + bias
    attitude = Slerp(timestamps, rotation)
    residual_test = ((prism + bias @ r.T) - goal)[holdout]
    report = dict(heldout_position_m=summarize(np.linalg.norm(residual_test, axis=1)),
                  heldout_longitudinal_m=summarize(np.abs(residual_test @ axis)),
                  map_controls=int(train.sum()), withheld_controls=int(holdout.sum()),
                  approx="correction is interpolated in time using only mapping-run controls")
    args.output.mkdir()
    batches = args.output / "georeferenced_batches"
    batches.mkdir()
    point_set = []
    corrected_count = 0
    expected = 0
    with rosbag.Bag(str(args.bag)) as source:
        for n, (_, cloud, _) in enumerate(source.read_messages(topics=["/ouster/points"])):
            expected += 1
            point, offset = unpack_points(cloud)
            start = cloud.header.stamp.to_sec()
            regular = offset.min() <= 25_000_000 and 25_000_000 <= offset.max() <= 120_000_000
            if start + .10 < timestamps[0] or start > timestamps[-1]:
                continue
            unique, indices = np.unique(offset, return_inverse=True)
            t = np.clip(start + unique * 1e-9, timestamps[0], timestamps[-1])
            if not regular:
                t[:] = np.clip(start + .10, timestamps[0], timestamps[-1])
            ang = attitude(t)
            loc = np.column_stack([np.interp(t, timestamps, v) for v in translation.T])
            point[:, :3] += [-.006253, .011775, -.007645]
            point[:, :3] = ang[indices].apply(point[:, :3]) + loc[indices]
            point_set.append(point)
            corrected_count += 1
            if len(point_set) == 80:
                pcd(batches / f"{n:04d}.pcd", np.concatenate(point_set), ["x", "y", "z", "intensity"])
                point_set.clear()
                print(n, corrected_count, flush=True)
    if point_set:
        pcd(batches / "tail.pcd", np.concatenate(point_set), ["x", "y", "z", "intensity"])
    target = args.output / "target"
    target.mkdir()
    report.update(merge_map(batches, target))
    report.update(mapping_scans=expected, georeferenced_scans=corrected_count)
    corrected_span = np.ptp((prism[valid] + bias[valid] @ r.T) @ axis)
    report["corrected_axial_span_m"] = corrected_span
    report["survey_axial_span_m"] = np.ptp(goal[valid] @ axis)
    (args.output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(report, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("odom", type=Path)
    parser.add_argument("reference", type=Path)
    parser.add_argument("fit", type=Path)
    parser.add_argument("output", type=Path)
    build(parser.parse_args())


if __name__ == "__main__":
    main()
