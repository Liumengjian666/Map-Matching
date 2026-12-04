"""Create independently cropped Leica tiles and common causal sensor windows."""
import argparse
from pathlib import Path
import csv
import os

import numpy as np
from scipy.spatial.transform import Rotation

from fixture import records,pose
from surface import cache_file,subsample
from verify_theory import load_map


def tile(a):
    positions={int(r["frame"]):r for r in records(a.trajectory)}
    a.output.mkdir(parents=True,exist_ok=True)
    raw=load_map(a.leica)
    for frame in a.frames:
        x=pose(positions[frame],"ndt")[:3]
        out=a.output/f"tile{frame}.npz"
        if not out.exists():
            parts=[z[(abs(z-x)<=9.5).all(axis=1)] for z in np.array_split(raw,64)]
            p=subsample(np.concatenate(parts),.035)
            cache_file(p,x,out)
        with np.load(out) as file:
            m=np.c_[file["p"],file["stable"],file["normal"],file["detail"]].astype("<f4")
        with (a.output/f"tile{frame}.pcd").open("wb") as stream:
            stream.write(("VERSION .7\nFIELDS x y z intensity normal_x normal_y normal_z curvature\n"
                          "SIZE 4 4 4 4 4 4 4 4\nTYPE F F F F F F F F\nCOUNT 1 1 1 1 1 1 1 1\n"
                          f"WIDTH {len(m)}\nHEIGHT 1\nPOINTS {len(m)}\nDATA binary\n").encode())
            m.tofile(stream)
        print(frame,len(m),flush=True)


def window(a):
    hist={int(r["frame"]):r for r in records(a.trajectory)}
    a.output.mkdir(parents=True,exist_ok=False)
    p=pose(hist[a.start-1],"state") if a.start>0 else pose(hist[0],"pred")
    ref=np.r_[p[:3],0.,Rotation.from_euler("XYZ",p[3:]).as_quat()]
    np.savetxt(a.output/"anchor.tsv",ref[None,:],fmt="%.17g")
    imu_rot=Rotation.from_quat([.004028,-.002505,.003725,.999982])
    t0=int(hist[max(0,a.start-1)]["stamp_ns"])
    t1=int(hist[a.end]["stamp_ns"])
    with (a.output/"scans.tsv").open("w") as f:
        for i in range(a.start,a.end+1):
            p=a.scans/f"scan{i}.pcd"
            link=a.output/p.name
            os.symlink(p.resolve(strict=True),link)
            print(hist[i]["stamp_ns"],p.name,file=f)
    with a.imu.open() as f, (a.output/"imu.tsv").open("w") as g:
        for row in csv.DictReader(f):
            ns=int(row["ns"])
            if t0<ns<=t1:
                accel=imu_rot.apply([float(row[k]) for k in ("ax","ay","az")])
                gyro=imu_rot.apply([float(row[k]) for k in ("wx","wy","wz")])
                print(ns,*accel,*gyro,file=g)
    if a.bag:
        import rosbag
        import rospy
        from sensor_msgs.msg import Imu,PointField
        from sensor_msgs import point_cloud2
        from std_msgs.msg import Header
        stamp=lambda x:rospy.Time(int(x)//10**9,int(x)%10**9)
        fields=[PointField(name=n,offset=4*i,datatype=PointField.FLOAT32,count=1)
                for i,n in enumerate(("x","y","z","intensity"))]
        events={}
        for i in range(a.start,a.end+1):
            path=a.scans/f"scan{i}.pcd"
            with path.open("rb") as f:
                while f.readline().strip()!=b"DATA binary":
                    if f.tell()>4096:raise ValueError(path)
                xyz=np.fromfile(f,dtype="<f4").reshape(-1,4)
            ns=int(hist[i]["stamp_ns"])
            events[ns]=("/os_cloud_node/points",point_cloud2.create_cloud(Header(stamp=stamp(ns),frame_id="os_sensor"),fields,xyz))
        with a.imu.open() as f:
            for row in csv.DictReader(f):
                ns=int(row["ns"])
                if t0<ns<=t1:
                    msg=Imu(header=Header(stamp=stamp(ns),frame_id="body_imu"))
                    msg.linear_acceleration.x,msg.linear_acceleration.y,msg.linear_acceleration.z=(float(row[k]) for k in ("ax","ay","az"))
                    msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z=(float(row[k]) for k in ("wx","wy","wz"))
                    events[ns]=("/stim300/imu/data_raw",msg)
        with rosbag.Bag(str(a.output/"sensor_window.bag"),"w",compression="lz4") as f:
            for ns,(topic,m) in sorted(events.items()):f.write(topic,m,stamp(ns))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    commands=p.add_subparsers(dest="action",required=True)
    t=commands.add_parser("tile")
    for key in ("trajectory","leica","output"):t.add_argument(key,type=Path)
    t.add_argument("frames",nargs="+",type=int)
    w=commands.add_parser("window")
    for key in ("trajectory","imu","scans","output"):w.add_argument(key,type=Path)
    w.add_argument("start",type=int);w.add_argument("end",type=int);w.add_argument("--bag",action="store_true")
    a=p.parse_args()
    (tile if a.action=="tile" else window)(a)
