#!/usr/bin/env python3
"""Prepare a cross-run input smoke test with the preserved T11 replay core."""
import argparse
import json
from pathlib import Path

import numpy as np
import rosbag
from scipy.spatial import cKDTree


def pcd(path, points, fields):
    count = len(points)
    repeated = lambda value: " ".join([value] * len(fields))
    header = (
        f"VERSION .7\nFIELDS {' '.join(fields)}\nSIZE {repeated('4')}\n"
        f"TYPE {repeated('F')}\nCOUNT {repeated('1')}\nWIDTH {count}\nHEIGHT 1\n"
        f"POINTS {count}\nDATA binary\n"
    )
    path.write_bytes(header.encode() + points.astype("<f4", copy=False).tobytes())


def build_smoke_target(raw, output):
    header, payload = raw.read_bytes().split(b"DATA binary\n", 1)
    fields = next(line.split()[1:] for line in header.splitlines() if line.startswith(b"FIELDS "))
    if fields[:4] != [b"x", b"y", b"z", b"intensity"]:
        raise ValueError("unexpected COIN-LIO map fields")
    points = np.frombuffer(payload, "<f4").reshape(-1, len(fields))
    points = points[np.isfinite(points[:, :3]).all(axis=1), :4]
    voxels, index = np.unique(np.floor(points[:, :3] / .15).astype(np.int32),
                              axis=0, return_inverse=True)
    counts = np.bincount(index)
    target = np.column_stack([np.bincount(index, weights=v) / counts for v in points.T])
    pcd(output / "map.pcd", target, ["x", "y", "z", "intensity"])
    xyz = target[:, :3]
    cache = output / "legacy_cache"
    cache.mkdir()
    # The inherited bridge starts an R4 worker even for arms that never call it.
    np.savez_compressed(cache / "enwide_bootstrap_035.npz", p=xyz)
    normal_map = np.zeros((len(target), 8))
    normal_map[:, :3] = xyz
    for i, near in enumerate(cKDTree(xyz).query_ball_point(xyz, .36)):
        if len(near) < 7:
            continue
        centered = xyz[near] - xyz[near].mean(axis=0)
        values, directions = np.linalg.eigh(centered.T @ centered / len(near))
        if values[1] > 0 and values[0] / values[1] <= .15:
            normal_map[i, 3] = 1
            normal_map[i, 4:7] = directions[:, 0]
    pcd(output / "normals.pcd", normal_map, [
        "x", "y", "z", "intensity", "normal_x", "normal_y", "normal_z", "curvature"
    ])
    return {"source_map_points": len(points), "voxel_count": len(voxels),
            "valid_normals": int(normal_map[:, 3].sum())}


def vec3(value):
    return value.x, value.y, value.z


def prepare_query(bag, odometry, metadata, output):
    calibration = json.loads(metadata.read_text())
    sensor_from_imu = np.asarray(calibration["imu_intrinsics"]["imu_to_sensor_transform"],
                                 dtype=float).reshape(4, 4)
    sensor_from_imu[:3, 3] *= .001
    imu_from_sensor = np.linalg.inv(sensor_from_imu)
    with rosbag.Bag(str(odometry)) as source:
        _, data, _ = next(source.read_messages(topics=["/Odometry"]))
        pose = data.pose.pose
    orientation = pose.orientation
    with (output / "anchor.tsv").open("w") as anchor:
        print(*vec3(pose.position), 0, *vec3(orientation), orientation.w, file=anchor)

    point_names = ("x", "y", "z", "intensity", "t")
    scan_stats, imu_stats = [], []
    with rosbag.Bag(str(bag)) as source, (output / "scans.tsv").open("w") as scans:
        for topic, message, received in source.read_messages(topics=["/ouster/imu", "/ouster/points"]):
            stamp = message.header.stamp.to_nsec()
            if topic == "/ouster/imu":
                imu_stats.append((stamp, *vec3(message.linear_acceleration),
                                  *vec3(message.angular_velocity)))
                continue
            expected = {field.name: field for field in message.fields}
            if (message.is_bigendian or message.row_step != message.width * message.point_step or
                    [expected[name].datatype for name in point_names] != [7, 7, 7, 7, 6]):
                raise ValueError("unexpected Ouster schema")
            layout = np.dtype({"names": point_names, "formats": ["<f4"] * 4 + ["<u4"],
                               "offsets": [expected[name].offset for name in point_names],
                               "itemsize": message.point_step})
            data = np.frombuffer(message.data, layout)
            points = np.column_stack([data[name] for name in point_names[:4]])
            valid = np.isfinite(points).all(axis=1) & ((points[:, :3] ** 2).sum(axis=1) > .01)
            points = points[valid]
            points[:, :3] = points[:, :3] @ imu_from_sensor[:3, :3].T + imu_from_sensor[:3, 3]
            name = f"scan_{len(scan_stats):04d}.pcd"
            pcd(output / name, points, point_names[:4])
            print(stamp, name, file=scans)
            scan_stats.append((stamp, received.to_nsec() - stamp, int(data["t"][valid].max()),
                               len(points)))
    with (output / "imu.tsv").open("w") as imu:
        for row in imu_stats:
            if scan_stats[0][0] - 200_000_000 <= row[0] <= scan_stats[-1][0]:
                print(*row, file=imu)
    if min(np.diff([r[0] for r in imu_stats])) <= 0 or min(np.diff([r[0] for r in scan_stats])) <= 0:
        raise ValueError("non-monotonic timestamps")
    return {
        "sensor_to_imu_m": imu_from_sensor[:3, 3].tolist(),
        "scan_count": len(scan_stats), "imu_count_in_bag": len(imu_stats),
        "scan_period_ms": np.median(np.diff([r[0] for r in scan_stats])) / 1e6,
        "imu_period_ms": np.median(np.diff([r[0] for r in imu_stats])) / 1e6,
        "scan_time_offset_max_ms_median": np.median([r[2] for r in scan_stats]) / 1e6,
        "scan_record_delay_ms_median": np.median([r[1] for r in scan_stats]) / 1e6,
        "median_imu_acceleration_norm": np.median(np.linalg.norm(np.array(imu_stats)[:, 1:4], axis=1)),
        "first_scan_stamp_ns": scan_stats[0][0],
        "last_scan_stamp_ns": scan_stats[-1][0],
        "motion_deskew": False
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mapping_pcd", type=Path)
    parser.add_argument("mapping_odom", type=Path)
    parser.add_argument("query_bag", type=Path)
    parser.add_argument("metadata", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir()
    stats = build_smoke_target(args.mapping_pcd, args.output)
    stats.update(prepare_query(args.query_bag, args.mapping_odom, args.metadata, args.output))
    (args.output / "preparation.json").write_text(json.dumps(stats, indent=2) + "\n")


if __name__ == "__main__":
    main()
