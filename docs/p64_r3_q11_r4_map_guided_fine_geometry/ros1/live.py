#!/usr/bin/env python3
"""Stream prepared real ROS1 scan/IMU messages through the actual causal binary."""
from collections import deque
import csv
import os
from pathlib import Path
import shutil
import subprocess
import sys
from threading import Lock
import time

import numpy as np
from scipy.spatial.transform import Rotation

import rospy
from sensor_msgs.msg import PointCloud2, Imu
from sensor_msgs import point_cloud2
from geometry_msgs.msg import Point, PoseArray, Pose, PoseStamped, TransformStamped
import tf2_ros
from nav_msgs.msg import Path as NavPath
from std_msgs.msg import Header
from visualization_msgs.msg import Marker

HERE=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(HERE))
from surface import read_pcd, pcd, transform


def ros_time(ns):
    return rospy.Time(int(ns//10**9),int(ns%10**9))


def set_pose(m):
    p=Pose()
    p.position.x,p.position.y,p.position.z=m[:3,3]
    p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w=Rotation.from_matrix(m[:3,:3]).as_quat()
    return p


class Live:
    def __init__(self):
        self.root=Path(rospy.get_param("~output"))
        self.root.mkdir(parents=True,exist_ok=False)
        self.ins=self.root/"input"
        self.ins.mkdir()
        self.imu=deque()
        self.scans=deque()
        self.scan_by_ns={}
        self.lock=Lock()
        self.seen=0
        self.last_cb=0.
        self.stop_count=int(rospy.get_param("~finish_after_scans",0))
        self.start_ns=int(rospy.get_param("~start_ns","0"))
        self.imu_rotation=Rotation.from_quat(rospy.get_param("~imu_quaternion_xyzw",[0.,0.,0.,1.])).as_matrix()
        self.ouster=rospy.get_param("~ouster_xyzi",False)
        if self.ouster:
            prefix=next(HERE.parent.glob("p64_r3_q11_r5_fusionportable*"))
            sys.path.insert(0,str(prefix))
            from prepare_prefix_replay import pointcloud_xyzi, write_pcd
            self.read_scan=pointcloud_xyzi
            self.write_scan=write_pcd
        self.sonar={}
        for key in ("map","scan","strong","details","retained","removed","target_matches"):
            self.sonar[key]=rospy.Publisher("~"+key,PointCloud2,queue_size=1,latch=key=="map")
        self.path_pub=rospy.Publisher("~trajectory",NavPath,queue_size=1,latch=True)
        self.cand_pub=rospy.Publisher("~candidates",PoseArray,queue_size=1)
        self.weak_pub=rospy.Publisher("~weak_axis",Marker,queue_size=1)
        self.ref_pub=rospy.Publisher("~reference",NavPath,queue_size=1,latch=True)
        self.path=NavPath(header=Header(frame_id="map"))
        self.tf=tf2_ros.TransformBroadcaster()
        self.socket=self.root/"worker.sock"
        self.track=self.root/"track"
        env=dict(os.environ,OMP_NUM_THREADS="1",OPENBLAS_NUM_THREADS="1",R3_SOCKET=str(self.socket),
                      R2_SEARCH_S="1.5",R3_BANK="1",R3_EXPORT_STRONG="1",
                      LD_LIBRARY_PATH="/opt/ros/noetic/lib",LD_PRELOAD="/lib/x86_64-linux-gnu/libusb-1.0.so.0")
        self.worker=subprocess.Popen([sys.executable,str(HERE/"guided_worker.py"),str(self.socket),
                                        rospy.get_param("~cache")],env=env,
                                       stdout=(self.root/"worker.log").open("w"),stderr=subprocess.STDOUT)
        deadline=time.monotonic()+25
        while not self.socket.is_socket():
            if self.worker.poll() is not None or time.monotonic()>=deadline:
                raise RuntimeError("cache worker failed to start")
            time.sleep(.025)
        shutil.copyfile(rospy.get_param("~anchor"),self.ins/"anchor.tsv")
        for name in ("scans.tsv","imu.tsv"):
            os.mkfifo(str(self.ins/name))
        self.engine=subprocess.Popen([rospy.get_param("~runner"),str(self.ins),rospy.get_param("~map"),
            str(self.track),rospy.get_param("~arm","R4_C"),"-1","6","S3",str(HERE/"guided_worker.py")],
            env=env,stdout=(self.root/"engine.log").open("w"),stderr=subprocess.STDOUT)
        self.sf=(self.ins/"scans.tsv").open("w",buffering=1)
        self.imuf=(self.ins/"imu.tsv").open("w",buffering=1)
        self.map=read_pcd(Path(rospy.get_param("~map")))
        self.publish_cloud("map",self.map,0)
        reference=rospy.get_param("~reference","")
        if reference:
            path=NavPath(header=Header(frame_id="map"))
            for t,x,y,z,qx,qy,qz,qw in np.loadtxt(reference,ndmin=2):
                pose=PoseStamped(header=Header(stamp=rospy.Time.from_sec(t),frame_id="map"))
                pose.pose.position.x,pose.pose.position.y,pose.pose.position.z=x,y,z
                pose.pose.orientation.x,pose.pose.orientation.y,pose.pose.orientation.z,pose.pose.orientation.w=qx,qy,qz,qw
                path.poses.append(pose)
            self.ref_pub.publish(path)
        rospy.Subscriber(rospy.get_param("~imu_topic","/gpsimu_driver/imu_data"),
                         Imu,self.observe_imu,queue_size=1000)
        rospy.Subscriber(rospy.get_param("~lidar_topic","/velodyne_points"),
                         PointCloud2,self.observe_scan,queue_size=30,buff_size=64*1024*1024)
        rospy.on_shutdown(self.close)
        self.reader=None
        self.headers=None
        self.last_imu_written=-1

    def publish_cloud(self,name,points,ns):
        msg=point_cloud2.create_cloud_xyz32(Header(stamp=ros_time(ns),frame_id="map"),points.tolist())
        self.sonar[name].publish(msg)

    def observe_scan(self,msg):
        ns=msg.header.stamp.to_nsec()
        if ns<self.start_ns:
            return
        data=(self.read_scan(msg) if self.ouster else
              np.array(list(point_cloud2.read_points(msg,("x","y","z"),skip_nans=True))))
        if len(data)<10:
            return
        with self.lock:
            if self.stop_count and self.seen>=self.stop_count:
                return
            self.seen+=1
            self.scans.append((ns,data))
            self.last_cb=time.monotonic()

    def observe_imu(self,msg):
        ns=msg.header.stamp.to_nsec()
        if ns<self.start_ns:
            return
        a,w=msg.linear_acceleration,msg.angular_velocity
        with self.lock:
            accel=self.imu_rotation @ [a.x,a.y,a.z]
            gyro=self.imu_rotation @ [w.x,w.y,w.z]
            self.imu.append((ns,(*accel,*gyro)))
            self.last_cb=time.monotonic()

    def published(self):
        f=self.track/"trajectory.csv"
        if self.reader is None and f.is_file():
            self.reader=f.open()
            line=self.reader.readline()
            if not line:
                self.reader.close()
                self.reader=None
                return
            self.headers=next(csv.reader([line]))
        if self.reader is None:
            return
        for line in self.reader:
            values=next(csv.reader([line]))
            if len(values)!=len(self.headers):
                raise RuntimeError("causal output schema mismatch")
            r=dict(zip(self.headers,values))
            ns=int(r["stamp_ns"])
            T=np.array([[float(r[f"state{i}{j}"]) for j in range(4)] for i in range(4)])
            entry=PoseStamped(header=Header(stamp=ros_time(ns),frame_id="map"),pose=set_pose(T))
            self.path.poses.append(entry)
            self.path.header=entry.header
            self.path_pub.publish(self.path)
            tf=TransformStamped(header=entry.header,child_frame_id="r4_lidar")
            tf.transform.translation.x,tf.transform.translation.y,tf.transform.translation.z=T[:3,3]
            tf.transform.rotation=entry.pose.orientation
            self.tf.sendTransform(tf)
            source=self.scan_by_ns.pop(ns,None)
            if source is not None:
                self.publish_cloud("scan",transform(read_pcd(source),T),ns)
            event=self.track/f"r2_{r['frame']}"
            f=event/"slots.tsv"
            if f.exists():
                data=np.loadtxt(f,ndmin=2)
                self.cand_pub.publish(PoseArray(header=entry.header,poses=[set_pose(v.reshape(4,4)) for v in data[:,4:]]))
                axis_file=event/"axis.tsv"
                pred_file=event/"pred.tsv"
                if axis_file.is_file() and pred_file.is_file():
                    axis=np.loadtxt(axis_file).ravel()[:3]
                    direction=np.loadtxt(pred_file).reshape(4,4)[:3,:3]@axis
                    norm=np.linalg.norm(direction)
                    if norm>1e-6:
                        start=T[:3,3]
                        end=start+direction/norm
                        marker=Marker(header=entry.header,ns="weak_translation",id=0,type=Marker.ARROW)
                        marker.pose.orientation.w=1.
                        marker.points=[Point(*start),Point(*end)]
                        marker.scale.x,marker.scale.y,marker.scale.z=.04,.09,.15
                        marker.color.r,marker.color.g,marker.color.a=1.,.5,1.
                        marker.lifetime=rospy.Duration(1.)
                        self.weak_pub.publish(marker)
                for topic,name in (("details","matches_scan"),("retained","retained"),("removed","removed"),
                                   ("target_matches","matches_map"),("strong","strong")):
                    p=event/f"{name}.pcd"
                    if p.is_file():
                        xyz=read_pcd(p)
                        if topic=="strong":
                            xyz=transform(xyz,T)
                        self.publish_cloud(topic,xyz,ns)

    def loop(self):
        fed=0
        finalized=False
        while not rospy.is_shutdown():
            self.published()
            if self.engine.poll() is not None:
                self.published()
                rospy.loginfo("R4 processed %d scans",len(self.path.poses))
                break
            with self.lock:
                final=self.stop_count>0 and self.seen==self.stop_count and time.monotonic()-self.last_cb>.25
                ready=bool(self.scans) and (final or (self.imu and self.imu[-1][0]>self.scans[0][0]))
                if ready:
                    ns,points=self.scans.popleft()
                    send=[]
                    while self.imu and self.imu[0][0]<=ns:
                        send.append(self.imu.popleft())
                    if self.imu:
                        send.append(self.imu[0])
                else:
                    send=[]
            if ready:
                file=self.ins/f"scan_{fed:04}.pcd"
                if self.ouster:
                    self.write_scan(file,points)
                else:
                    pcd(file,points)
                self.scan_by_ns[ns]=file
                for i,imu in send:
                    if i>self.last_imu_written and (not self.stop_count or fed+1<self.stop_count or i<=ns):
                        print(i,*imu,file=self.imuf)
                        self.last_imu_written=i
                print(ns,file.name,file=self.sf)
                fed+=1
            if final and not self.scans and not finalized:
                self.sf.close()
                self.imuf.close()
                finalized=True
            time.sleep(.02)

    def close(self):
        self.engine.terminate()
        self.worker.terminate()


if __name__=="__main__":
    rospy.init_node("r4_live")
    node=Live()
    node.loop()
    rospy.spin()
