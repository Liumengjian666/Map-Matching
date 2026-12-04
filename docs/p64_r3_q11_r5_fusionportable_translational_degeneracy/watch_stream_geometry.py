"""Sample visible-surface information as the bounded full replay consumes scans."""

import argparse
import csv
import os
from pathlib import Path
from time import sleep

from pointplane_corridor import Map, geometry, pose, read_pcd, voxel


def run(root, map_path, stride, engine_pid):
    directory = root/"spool"
    trajectory = root/"track"/"trajectory.csv"
    pending = {}
    attempted = set()
    processed = set()
    target = Map(read_pcd(map_path))
    with (root/"visible_geometry.csv").open("x", buffering=1) as output:
        writer = csv.writer(output, lineterminator="\n")
        writer.writerow(["frame","stamp_ns","source_points","valid_associations","translation_eigen",
                         "rotation_eigen","conditioned_translation_eigen","weak_map_axis","angle_to_map_x_deg",
                         "weak_information_ratio","conditioned_translation_condition","rotation_condition",
                         "information_6x6_row_major"])
        while True:
            for path in directory.glob("scan*.pcd"):
                frame = int(path.stem[4:])
                if frame % stride or frame in attempted:
                    continue
                try:
                    before = path.stat()
                    data = read_pcd(path)
                    after = path.stat()
                except (FileNotFoundError, ValueError):
                    continue
                if before.st_size != after.st_size or not len(data):
                    continue
                pending[frame] = voxel(data,.20)
                attempted.add(frame)
            if pending and trajectory.exists():
                with trajectory.open() as f:
                    for row in csv.DictReader(f):
                        if row["frame"] is None or row["state33"] is None:
                            continue
                        frame = int(row["frame"])
                        if frame not in pending:
                            continue
                        source = pending.pop(frame)
                        rotation, position = pose(row,"state")
                        jacobian, _ = target.linearize(source,rotation,position)
                        if len(jacobian) >= 30:
                            writer.writerow([frame,row["stamp_ns"],len(source),len(jacobian),*geometry(jacobian)])
                        processed.add(frame)
            try:
                os.kill(engine_pid,0)
            except ProcessLookupError:
                print(f"captured {len(attempted)} scans, joined {len(processed)} to native poses")
                break
            sleep(.20)


if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("root",type=Path)
    p.add_argument("map",type=Path)
    p.add_argument("engine_pid",type=int)
    p.add_argument("--stride",type=int,default=10)
    a=p.parse_args()
    run(a.root,a.map,a.stride,a.engine_pid)
