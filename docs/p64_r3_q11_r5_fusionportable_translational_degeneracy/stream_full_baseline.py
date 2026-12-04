"""Run the existing research NDT/UKF engine on a sequential corridor stream."""

import argparse
from collections import deque
import os
from pathlib import Path
import subprocess
from time import monotonic, sleep

import numpy as np
from scipy.spatial.transform import Rotation

from prepare_prefix_replay import IMU, LIDAR, open_sensor_stream, pointcloud_xyzi, write_pcd


def replay(args, compressed, engine):
    anchor = np.loadtxt(args.reference, max_rows=1)
    start_ns = round(anchor[0] * 1e9)
    conversion = Rotation.from_quat([.004028, -.002505, .003725, .999982]).as_matrix()
    spool = args.output / "spool"
    output = args.output / "track"
    paths = deque()
    received = deque()
    last_imu = last_lidar = 0
    frame = 0
    processed = -1
    report_read = None

    def prune():
        nonlocal processed, report_read
        report = output / "trajectory.csv"
        if report_read is None and report.exists() and report.stat().st_size:
            report_read = report.open()
            report_read.readline()
        if report_read is not None:
            while True:
                pos = report_read.tell()
                line = report_read.readline()
                if not line.endswith("\n"):
                    report_read.seek(pos)
                    break
                processed = int(line.split(",", 1)[0])
            while paths and paths[0][0] <= processed:
                _, path = paths.popleft()
                path.unlink()

    args.direct = True
    with (spool/"scans.tsv").open("w", buffering=1) as scans, (
            spool/"imu.tsv").open("w", buffering=1) as imu, open_sensor_stream(args, compressed, {}) as events:
        for topic, msg in events:
            stamp = msg.header.stamp.to_nsec()
            if stamp < start_ns:
                continue
            if topic == IMU:
                if stamp <= last_imu:
                    raise ValueError(f"non-increasing IMU stamp: {stamp}")
                last_imu = stamp
                a, w = msg.linear_acceleration, msg.angular_velocity
                received.append((stamp, *(conversion @ [a.x,a.y,a.z]), *(conversion @ [w.x,w.y,w.z])))
                continue
            if topic != LIDAR or stamp <= last_lidar:
                raise ValueError(f"non-increasing LiDAR stamp: {stamp}")
            last_lidar = stamp
            wait_until = monotonic()+120
            while len(paths) >= 64:
                prune()
                if engine.poll() is not None or monotonic() > wait_until:
                    raise RuntimeError("engine stopped consuming scans")
                sleep(.05)
            path = spool/f"scan{frame:04d}.pcd"
            write_pcd(path, pointcloud_xyzi(msg))
            paths.append((frame, path))
            print(stamp, path.name, file=scans)
            while received and received[0][0] <= stamp:
                print(*received.popleft(), file=imu)
            if frame % 100 == 0:
                prune()
                print(f"queued frame {frame}, processed {processed}", flush=True)
            frame += 1
            if args.limit and frame >= args.limit:
                break
        # The final scan can finish when the IMU stream reaches EOF.
        imu.close()
        scans.close()
    if engine.wait(timeout=180):
        raise RuntimeError("engine failed; see engine.log")
    prune()
    if report_read is not None:
        report_read.close()
    if frame != processed+1:
        raise RuntimeError(f"engine completed {processed+1} of {frame} scans")
    print(f"finished {frame} scans", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("download", "metadata", "reference", "output", "runner", "map"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--limit", type=int, default=0)
    args = parser.parse_args()
    args.output = args.output.resolve()
    with args.metadata.open("rb") as index, args.download.open("rb") as compressed:
        expected = index.read(32)
        if len(expected) != 32 or compressed.read(32) != expected:
            raise ValueError("archive header does not match the corridor archive")
        spool = args.output/"spool"
        spool.mkdir(parents=True)
        anchor = np.loadtxt(args.reference, max_rows=1)
        np.savetxt(spool/"anchor.tsv", np.r_[anchor[1:4], 0., anchor[4:]][None, :])
        os.mkfifo(spool/"scans.tsv")
        os.mkfifo(spool/"imu.tsv")
        env = dict(os.environ, OMP_NUM_THREADS="1",
                   LD_PRELOAD="/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0")
        with (args.output/"engine.log").open("w") as log:
            engine = subprocess.Popen(
                [str(args.runner.resolve()), str(spool), str(args.map.resolve()),
                 str(args.output/"track"), "A", "-1", "0", "S0", "/dev/null"],
                stdout=log, stderr=subprocess.STDOUT, env=env,
            )
            try:
                replay(args, compressed, engine)
            finally:
                if engine.poll() is None:
                    engine.terminate()
                    engine.wait()


if __name__ == "__main__":
    main()
