#!/usr/bin/env python3
"""Package the same ENWIDE input used by the core as timestamped ROS sensor messages."""
import argparse
from pathlib import Path

import rosbag
import rospy
from sensor_msgs.msg import Imu, PointCloud2, PointField
from std_msgs.msg import Header


def time_ns(ns):
    return rospy.Time(ns // 10**9, ns % 10**9)


def prepare_bag(root, path):
    imu_rows = iter((root / "imu.tsv").read_text().splitlines())
    record = next(imu_rows, None)
    with rosbag.Bag(str(path), "w") as bag, (root / "scans.tsv").open() as scans:
        for scan in scans:
            ns, name = scan.split()
            ns = int(ns)
            while record is not None and int(record.split()[0]) <= ns:
                stamp, ax, ay, az, gx, gy, gz = record.split()
                msg = Imu(header=Header(stamp=time_ns(int(stamp)), frame_id="os_imu"))
                msg.orientation_covariance[0] = -1
                msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = map(float, (ax, ay, az))
                msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = map(float, (gx, gy, gz))
                bag.write("/ouster/imu", msg, msg.header.stamp)
                record = next(imu_rows, None)
            head, payload = (root / name).read_bytes().split(b"DATA binary\n", 1)
            if b"FIELDS x y z intensity\n" not in head or len(payload) % 16:
                raise ValueError(f"unexpected XYZI payload for {name}")
            fields = [PointField(field, i * 4, PointField.FLOAT32, 1)
                      for i, field in enumerate(("x", "y", "z", "intensity"))]
            cloud = PointCloud2(header=Header(stamp=time_ns(ns), frame_id="os_imu"),
                                height=1, width=len(payload) // 16, fields=fields,
                                point_step=16, row_step=len(payload), data=payload, is_dense=True)
            bag.write("/ouster/points_imu", cloud, cloud.header.stamp)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    prepare_bag(args.input, args.output)


if __name__ == "__main__":
    main()
