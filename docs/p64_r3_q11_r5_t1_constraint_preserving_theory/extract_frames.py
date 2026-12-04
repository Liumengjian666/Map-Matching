"""Recover exact corridor frames by their recorded localization timestamp."""
import argparse
import csv
import lzma
from pathlib import Path
import sys

import numpy as np

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / "p64_r3_q11_r5_fusionportable_translational_degeneracy"))
from filter_raw_rosbag import TYPES, messages
from prepare_prefix_replay import LIDAR, pointcloud_xyzi, write_pcd


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("archive", "trajectory", "output"):
        p.add_argument(name, type=Path)
    p.add_argument("frames", nargs="+", type=int)
    a = p.parse_args()
    with a.trajectory.open() as f:
        data = {int(r["frame"]): r for r in csv.DictReader(f)}
    requested = {int(data[i]["stamp_ns"]): i for i in a.frames}
    a.output.mkdir(parents=True, exist_ok=True)
    with a.archive.open("rb") as f:
        if f.read(6) != b"7z\xbc\xaf\x27\x1c":
            raise ValueError("archive signature mismatch")
        f.seek(32)
        with lzma.LZMAFile(f, format=lzma.FORMAT_RAW,
                          filters=[dict(id=lzma.FILTER_LZMA2, dict_size=1<<24)]) as source:
            for _, dtype, _, _, raw in messages(source, (LIDAR,)):
                # The ROS Header starts with 32-bit sequence, seconds and nanoseconds.
                header = np.frombuffer(raw, "<u4", 3)
                stamp = int(header[1])*10**9+int(header[2])
                i = requested.pop(stamp, None)
                if i is None:
                    continue
                msg = TYPES[dtype]().deserialize(raw)
                write_pcd(a.output/f"scan{i}.pcd", pointcloud_xyzi(msg))
                fields = {v.name:v for v in msg.fields}
                if "t" in fields:
                    t = np.ndarray((msg.height,msg.width),dtype=">u4" if msg.is_bigendian else "<u4",
                                   buffer=msg.data,offset=fields["t"].offset,
                                   strides=(msg.row_step,msg.point_step))
                    np.savez_compressed(a.output/f"time{i}.npz", stamp=stamp, t=t)
                print(i, stamp, flush=True)
                if not requested:
                    return
    raise ValueError(f"missing frames {requested}")


if __name__ == "__main__":
    main()
