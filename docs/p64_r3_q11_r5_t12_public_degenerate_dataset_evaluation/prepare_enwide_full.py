#!/usr/bin/env python3
"""Prepare a frozen independent-run map and scan-end Ouster replay."""
import argparse
import json
from pathlib import Path

import numpy as np
import rosbag
from scipy.spatial.transform import Rotation

from prepare_enwide_smoke import build_smoke_target, pcd, vec3


def merge_map(folder, output):
    sums = {}
    raw_points = 0
    for path in sorted(folder.glob("*.pcd")):
        header, payload = path.read_bytes().split(b"DATA binary\n", 1)
        fields = next(line.split()[1:] for line in header.splitlines() if line.startswith(b"FIELDS "))
        if fields[:4] != [b"x", b"y", b"z", b"intensity"]:
            raise ValueError(f"unexpected COIN-LIO PCD: {path}")
        data = np.frombuffer(payload, "<f4").reshape(-1, len(fields))[:, :4]
        data = data[np.isfinite(data).all(axis=1)]
        raw_points += len(data)
        cell = np.floor(data[:, :3] / .15).astype(np.int32)
        if np.abs(cell).max() >= 32768:
            raise ValueError("map exceeds voxel encoding")
        key = ((cell[:, 0].astype("int64") + 32768) << 32
               | (cell[:, 1].astype("int64") + 32768) << 16
               | cell[:, 2].astype("int64") + 32768)
        unique, inverse = np.unique(key, return_inverse=True)
        moments = np.column_stack([np.bincount(inverse, weights=x) for x in data.T]
                                  + [np.bincount(inverse)])
        for k, moment in zip(unique.tolist(), moments):
            if k in sums:
                sums[k] += moment
            else:
                sums[k] = moment.copy()
        print(path.name, len(data), len(sums), flush=True)
    moments = np.asarray([sums[k] for k in sorted(sums)])
    centroids = moments[:, :4] / moments[:, 4:]
    fine_raw = output / "source_voxel_centroids.pcd"
    pcd(fine_raw, centroids, ["x", "y", "z", "intensity"])
    stats = build_smoke_target(fine_raw, output)
    stats["mapping_points_valid_before_voxel"] = raw_points
    return stats


def unpack_points(message):
    names = ("x", "y", "z", "intensity", "t")
    fields = {f.name: f for f in message.fields}
    if (message.is_bigendian or message.row_step != message.width * message.point_step or
            [fields[name].datatype for name in names] != [7, 7, 7, 7, 6]):
        raise ValueError("unexpected Ouster schema")
    layout = np.dtype({"names": names, "formats": ["<f4"] * 4 + ["<u4"],
                       "offsets": [fields[name].offset for name in names],
                       "itemsize": message.point_step})
    data = np.frombuffer(message.data, layout)
    points = np.column_stack([data[name] for name in names[:4]])
    keep = np.isfinite(points).all(axis=1) & ((points[:, :3] ** 2).sum(axis=1) > .01)
    return points[keep], data["t"][keep].astype("int64")


def deskew(points, timestamps, imu_ns, omega):
    # Angular compensation in the IMU frame. Translational motion is unavailable
    # before the frozen backend processes the scan, and is not estimated from GT.
    lo = np.searchsorted(imu_ns, timestamps.min(), side="right") - 1
    hi = np.searchsorted(imu_ns, timestamps.max())
    if lo < 0 or hi >= len(imu_ns) or max(np.diff(imu_ns[lo:hi + 1])) > 25_000_000:
        return points, False
    local = imu_ns[lo:hi + 1]
    data = omega[lo:hi + 1]
    quaternions = [Rotation.identity()]
    for dt, rate in zip(np.diff(local) * 1e-9, .5 * (data[:-1] + data[1:])):
        quaternions.append(quaternions[-1] * Rotation.from_rotvec(dt * rate))
    left = np.clip(np.searchsorted(local, timestamps, side="right") - 1, 0, len(local) - 2)
    elapsed = (timestamps - local[left]) * 1e-9
    sample = (Rotation.concatenate(quaternions)[left] *
              Rotation.from_rotvec(data[left] * elapsed[:, None]))
    end = sample[np.argmax(timestamps)]
    points[:, :3] = (end.inv() * sample).apply(points[:, :3])
    return points, True


def prepare_query(bag, odometry, metadata, output):
    calibration = json.loads(metadata.read_text())
    sensor_from_imu = np.asarray(calibration["imu_intrinsics"]["imu_to_sensor_transform"],
                                 dtype=float).reshape(4, 4)
    sensor_from_imu[:3, 3] *= .001
    imu_from_sensor = np.linalg.inv(sensor_from_imu)
    with rosbag.Bag(str(odometry)) as source:
        _, data, _ = next(source.read_messages(topics=["/Odometry"]))
        pose = data.pose.pose
    with (output / "anchor.tsv").open("w") as anchor:
        print(*vec3(pose.position), 0, *vec3(pose.orientation), pose.orientation.w, file=anchor)

    stats = {}
    with rosbag.Bag(str(bag)) as source:
        imu = [(msg.header.stamp.to_nsec(), *vec3(msg.linear_acceleration), *vec3(msg.angular_velocity))
               for _, msg, _ in source.read_messages(topics=["/ouster/imu"])]
        imu_ns = np.asarray([r[0] for r in imu], dtype="int64")
        omega = np.asarray([r[4:] for r in imu])
        if np.any(np.diff(imu_ns) <= 0):
            raise ValueError("non-monotonic IMU times")
        deskewed = 0
        irregular = []
        times = []
        with (output / "scans.tsv").open("w") as scans:
            for index, (_, msg, _) in enumerate(source.read_messages(topics=["/ouster/points"])):
                points, offset = unpack_points(msg)
                start = msg.header.stamp.to_nsec()
                end = start + int(offset.max())
                regular = (int(offset.min()) <= 25_000_000 and
                           25_000_000 <= end - start <= 120_000_000)
                if not regular:
                    irregular.append(index)
                    end = start + 100_000_000
                points[:, :3] = points[:, :3] @ imu_from_sensor[:3, :3].T + imu_from_sensor[:3, 3]
                corrected = False
                if regular:
                    points, corrected = deskew(points, start + offset, imu_ns, omega)
                name = f"scan_{index:04d}.pcd"
                pcd(output / name, points, ["x", "y", "z", "intensity"])
                print(end, name, file=scans)
                deskewed += int(corrected)
                times.append(end)
        if not np.all(np.diff(times) > 0):
            raise ValueError("non-monotonic LiDAR times")
    with (output / "imu.tsv").open("w") as data:
        for row in imu:
            if times[0] - 200_000_000 <= row[0] <= times[-1]:
                print(*row, file=data)
    stats.update(scan_count=len(times), imu_messages_in_bag=len(imu), deskewed_scans=deskewed,
                 first_scan_end_ns=times[0], last_scan_end_ns=times[-1], motion_model="gyro only",
                 irregular_offsets_no_deskew=irregular, T_I_S=imu_from_sensor.tolist())
    return stats


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("operation", choices=["map", "query"])
    parser.add_argument("path", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--odom", type=Path)
    parser.add_argument("--metadata", type=Path)
    args = parser.parse_args()
    args.output.mkdir()
    if args.operation == "map":
        metrics = merge_map(args.path, args.output)
    else:
        metrics = prepare_query(args.path, args.odom, args.metadata, args.output)
    (args.output / "preparation.json").write_text(json.dumps(metrics, indent=2) + "\n")
    print(metrics, flush=True)


if __name__ == "__main__":
    main()
