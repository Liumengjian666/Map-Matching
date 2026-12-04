"""Prepare a bounded, provisional corridor replay while the archive downloads."""
import argparse
from contextlib import contextmanager
import json
import lzma
from pathlib import Path

import numpy as np
import rosbag
from scipy.spatial.transform import Rotation

from filter_raw_rosbag import TYPES, keep, messages


LIDAR = "/os_cloud_node/points"
IMU = "/stim300/imu/data_raw"


@contextmanager
def open_sensor_stream(args, compressed, receipt):
    # The official 7z directory identifies one LZMA2:24 block at offset 32.
    with lzma.LZMAFile(compressed, format=lzma.FORMAT_RAW, filters=[
        {"id": lzma.FILTER_LZMA2, "dict_size": 1 << 24},
    ]) as payload:
        if args.direct:
            def decode():
                for topic, dtype, _, _, raw in messages(payload, (LIDAR, IMU)):
                    yield topic, TYPES[dtype]().deserialize(raw)
            yield decode()
            return
        bag_path = args.output / "sensors.partial.bag"
        receipt.update(keep(payload, bag_path, (LIDAR, IMU), args.frames + 10))
        if receipt["topics"][LIDAR]["count"] != args.frames + 10:
            raise ValueError("insufficient downloaded scans for this window")
    final_bag = bag_path.with_name("sensors.bag")
    bag_path.rename(final_bag)
    with rosbag.Bag(str(final_bag)) as bag:
        yield ((topic, msg) for topic, msg, _ in bag.read_messages(topics=[LIDAR, IMU]))


def write_pcd(path, points):
    count = len(points)
    with path.open("wb") as f:
        f.write((
            "VERSION .7\nFIELDS x y z intensity\nSIZE 4 4 4 4\n"
            "TYPE F F F F\nCOUNT 1 1 1 1\n"
            f"WIDTH {count}\nHEIGHT 1\nPOINTS {count}\nDATA binary\n"
        ).encode())
        points.astype("<f4", copy=False).tofile(f)


def pointcloud_xyzi(msg):
    fields = {field.name: field for field in msg.fields}
    columns = []
    for field in ("x", "y", "z", "intensity"):
        if fields[field].datatype != 7 or fields[field].count != 1:
            raise ValueError(f"unexpected Ouster field layout: {field}")
        values = np.ndarray(
            (msg.height, msg.width), dtype=">f4" if msg.is_bigendian else "<f4",
            buffer=msg.data, offset=fields[field].offset,
            strides=(msg.row_step, msg.point_step),
        )
        columns.append(values.ravel())
    points = np.column_stack(columns)
    valid = np.isfinite(points).all(axis=1) & (np.linalg.norm(points[:, :3], axis=1) > .1)
    return points[valid]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("download", type=Path)
    parser.add_argument("metadata", type=Path, help="verified corridor archive header")
    parser.add_argument("reference", type=Path)
    parser.add_argument("output", type=Path, help="new directory on a suitable volume")
    parser.add_argument("--frames", type=int, required=True)
    parser.add_argument("--direct", action="store_true", help="skip intermediate ROS bag")
    args = parser.parse_args()
    if args.frames <= 0:
        parser.error("--frames must be positive")
    with args.metadata.open("rb") as f:
        expected_header = f.read(32)
    with args.download.open("rb") as compressed:
        if len(expected_header) != 32 or compressed.read(32) != expected_header:
            raise ValueError("download header does not match the known corridor archive")
        export(args, compressed)


def export(args, compressed):
    args.output.mkdir()
    receipt = {}
    ref = np.loadtxt(args.reference, max_rows=1)
    start_ns = int(round(ref[0] * 1e9))
    np.savetxt(args.output / "anchor.tsv", np.r_[ref[1:4], 0., ref[4:]][None, :])
    imu_rows = []
    # Official ouster00.yaml, option 1. Provisional rotation-only conversion.
    rotation = Rotation.from_quat([.004028, -.002505, .003725, .999982]).as_matrix()
    count = 0
    with open_sensor_stream(args, compressed, receipt) as events, (args.output / "scans.tsv").open("w") as scans:
        for topic, msg in events:
            ns = msg.header.stamp.to_nsec()
            if ns < start_ns:
                continue
            if topic == IMU:
                a, g = msg.linear_acceleration, msg.angular_velocity
                imu_rows.append((ns, *(rotation @ [a.x, a.y, a.z]),
                                 *(rotation @ [g.x, g.y, g.z])))
                continue
            name = f"scan{count}.pcd"
            write_pcd(args.output / name, pointcloud_xyzi(msg))
            print(ns, name, file=scans)
            count += 1
            if count == args.frames:
                last_scan_ns = ns
                break
    if count != args.frames:
        raise ValueError("not enough scans after the reference anchor")
    with (args.output / "imu.tsv").open("w") as imu:
        for row in imu_rows:
            if row[0] <= last_scan_ns:
                print(*row, file=imu)
    print(json.dumps({"replay_frames": count, "archive_crc_verified": False, **receipt}, indent=2))


if __name__ == "__main__":
    main()
