"""Convert public Mid-360 input and evaluate its independent OptiTrack track."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
import rosbag
from scipy.spatial.transform import Rotation, Slerp

from fetch_public_window import START, END

MAP_SHA = "c72c5d6f19b622759f421f05c01c3ee09433ed9967a4b2df0f313129c744f158"
REF_SHA = "4d2cb85d45765292f3c101d5d3ad39630138c125bc6c6536201fe803d3d49ea1"
LIDAR = "/eve/lidar3d"
IMU = "/eve/livox/imu"
MOCAP = "/natnet_ros/eve/pose"
DATA = Path("/home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1")
MANIFEST = DATA/"gate2_048_diff_map_formal_01/MAP_MANIFEST.json"
REFERENCE = Path("/home/jian/p64_r3_q11_r5_ws/run/t6_incremental/support/nav_a_omni_mocap.bag")
XYZI = np.dtype({"names": ["x", "y", "z", "intensity"], "formats": ["<f4"] * 4,
                 "offsets": [0, 4, 8, 12], "itemsize": 26})


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def pose_interpolator(manifest):
    assert sha(REFERENCE) == REF_SHA
    observations = []
    with rosbag.Bag(str(REFERENCE)) as bag:
        for _, msg, _ in bag.read_messages(topics=[MOCAP]):
            ns = msg.header.stamp.to_nsec()
            if not (START-2)*10**9 <= ns <= (END+1)*10**9:
                continue
            assert msg.header.frame_id == "world"
            p,q = msg.pose.position, msg.pose.orientation
            observations.append((ns,[p.x,p.y,p.z],[q.x,q.y,q.z,q.w]))
    stamps,pos,quat = zip(*observations)
    assert (np.diff(stamps)>0).all()
    pos = np.asarray(pos)
    origin = stamps[0]
    timestamps = (np.asarray(stamps)-origin)/1e9
    rotation = Slerp(timestamps, Rotation.from_quat(quat))
    world_to_map = np.asarray(manifest["T_map_world"])
    lidar_to_base = np.asarray(manifest["T_base_lidar"])

    def lookup(ns):
        i = np.searchsorted(stamps,ns)
        if not 0<i<len(stamps) or stamps[i]-stamps[i-1] > 20_000_000:
            raise ValueError("reference interpolation outside frozen bracket coverage")
        t=(ns-origin)/1e9
        T = np.eye(4)
        T[:3,:3] = rotation(t).as_matrix()
        T[:3,3] = [np.interp(t,timestamps,axis) for axis in pos.T]
        return world_to_map @ T @ lidar_to_base, stamps[i]-stamps[i-1]
    return lookup


def prepare(source, out, lookup):
    out.mkdir()
    scans,imu = [],[]
    with rosbag.Bag(str(source)) as bag:
        for topic, msg, _ in bag.read_messages(topics=[LIDAR,IMU]):
            ns = msg.header.stamp.to_nsec()
            if topic == IMU:
                assert msg.header.frame_id == "livox_frame"
                a,w = msg.linear_acceleration,msg.angular_velocity
                imu.append([ns,a.x*9.80665,a.y*9.80665,a.z*9.80665,w.x,w.y,w.z])
                continue
            if not START*10**9<=ns<=END*10**9:
                continue
            assert msg.header.frame_id=="eve/lidar3d" and msg.point_step==26 and not msg.is_bigendian
            assert [(p.name,p.offset,p.datatype,p.count) for p in msg.fields][:4] == [
                (name,i*4,7,1) for i,name in enumerate(XYZI.names)]
            original = np.frombuffer(msg.data, dtype=XYZI)
            xyz = np.column_stack([original[name] for name in XYZI.names])
            filtered = xyz[np.isfinite(xyz).all(axis=1) & ((xyz[:,:3]**2).sum(1)>.04)]
            name = f"scan_{len(scans):04d}.pcd"
            n = len(filtered)
            header=(f"VERSION .7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n"
                    f"WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n")
            (out/name).write_bytes(header.encode()+filtered.astype("<f4",copy=False).tobytes())
            scans.append((ns,name))
    assert len(scans)>100 and len(imu)>1000 and (np.diff([r[0] for r in scans])>0).all()
    assert (np.diff([r[0] for r in imu])>0).all()
    (out/"scans.tsv").write_text("".join(f"{ns}\t{name}\n" for ns,name in scans))
    with (out/"imu.tsv").open("w") as file:
        csv.writer(file,delimiter="\t",lineterminator="\n").writerows(row for row in imu if row[0]<=scans[-1][0])
    # Reference is read exactly once for initialization; no reference file is present in replay inputs.
    init,_ = lookup(scans[0][0])
    seed = [*init[:3,3],0.,*Rotation.from_matrix(init[:3,:3]).as_quat()]
    (out/"anchor.tsv").write_text(" ".join(map(str,seed))+"\n")


def evaluate(replay, out, lookup):
    with replay.open() as file, out.open("w") as result:
        writer=csv.writer(result,lineterminator="\n")
        writer.writerow(["frame","stamp_ns","mocap_bracket_ns","error_x_m","error_y_m",
                         "error_z_m","ape_m","rotation_deg","updates"])
        for item in csv.DictReader(file):
            ns = int(item["stamp_ns"])
            pose = np.array([float(item[f"state{i}{j}"]) for i in range(4) for j in range(4)]).reshape(4,4)
            ref,bracket = lookup(ns)
            delta = pose[:3,3]-ref[:3,3]
            writer.writerow([item["frame"],ns,bracket,*delta,np.linalg.norm(delta),
                             np.degrees(Rotation.from_matrix(ref[:3,:3].T@pose[:3,:3]).magnitude()),item["updates"]])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("mode", choices=["prepare","evaluate"])
    p.add_argument("source",type=Path)
    p.add_argument("output",type=Path)
    args=p.parse_args()
    manifest=json.loads(MANIFEST.read_text())
    assert manifest["verdict"]=="DIFF_ONLY_PRIOR_MAP_PRODUCED_AND_SEALED"
    assert sha(Path(manifest["map_file"]))==MAP_SHA
    lookup=pose_interpolator(manifest)
    if args.mode=="prepare":
        prepare(args.source,args.output,lookup)
    else:
        evaluate(args.source,args.output,lookup)


if __name__=="__main__":
    main()
