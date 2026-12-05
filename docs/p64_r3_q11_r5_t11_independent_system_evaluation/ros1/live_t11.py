#!/usr/bin/env python3
"""Live sensor bridge with equivalent disk or volatile-memory PCD transport."""
import csv
import importlib.util
import os
import json
import resource
from pathlib import Path
import time

import numpy as np
import rospy

anchor=Path(__file__).resolve().parents[2]
upstream=next(anchor.glob("*t10_event*"))/"ros1"/"live_t10.py"
spec=importlib.util.spec_from_file_location("frozen_t10_ros_bridge",upstream)
legacy=importlib.util.module_from_spec(spec)
spec.loader.exec_module(legacy)
XYZI=np.dtype({"names":["x","y","z","intensity"],"formats":["<f4"]*4,
              "offsets":[0,4,8,12],"itemsize":26})


original_read_pcd=legacy.bridge_module.read_pcd


def count_aware_pcd(path):
    # The sealed IILABS binary PCD carries harmless zero tail padding.
    try:
        return original_read_pcd(path)
    except ValueError:
        header,body=path.read_bytes().split(b"DATA binary\n",1)
        if b"FIELDS x y z\n" not in header:
            raise
        count=int(next(line.split()[1] for line in header.splitlines() if line.startswith(b"POINTS ")))
        if any(body[count*12:]):
            raise ValueError("unexpected nonzero XYZ map tail")
        return np.frombuffer(body,dtype="<f4",count=count*3).reshape(count,3)


legacy.bridge_module.read_pcd=count_aware_pcd

def livox(message):
    if message.point_step!=26 or message.is_bigendian:
        raise ValueError("unexpected Livox PointCloud2 layout")
    value=np.frombuffer(message.data,dtype=XYZI)
    points=np.column_stack([value[name] for name in XYZI.names])
    keep=np.isfinite(points[:,:3]).all(axis=1)&((points[:,:3]**2).sum(1)>.04)
    return points[keep]


class Live(legacy.Live):
    def __init__(self):
        self.sensor=rospy.get_param("~sensor","ouster")
        self.imu_start=int(rospy.get_param("~imu_start_ns","0"))
        self.imu_scale=float(rospy.get_param("~imu_scale",1.))
        self.transport=rospy.get_param("~transport","memory")
        if self.transport not in {"disk","memory"}:
            raise ValueError("transport must be disk or memory")
        self.graphics=rospy.get_param("~visualize_messages",True)
        self.memory={}
        self.convert_times={}
        self.visual_ms=0.
        self.stage_file=None
        super().__init__()
        self.stage_file=(self.root/"bridge_stages.csv").open("w",buffering=1)
        self.stage=csv.writer(self.stage_file,lineterminator="\n")
        self.stage.writerow(["stamp_ns","phase","wall_ms","transport"])

    def observe_scan(self,message):
        ns=message.header.stamp.to_nsec()
        arrival=time.monotonic_ns()
        if ns<self.start_ns:return
        points=livox(message) if self.sensor=="livox" else self.read_scan(message)
        after=time.monotonic()
        if len(points)<10:return
        with self.lock:
            if self.stop_count and self.seen>=self.stop_count:return
            self.arrivals[ns]=arrival
            self.convert_times[ns]=(int(after*1e9)-arrival)/1e6
            self.latest_stamp=max(self.latest_stamp,ns)
            self.seen+=1
            self.accepted_count+=1
            self.peak_backlog=max(self.peak_backlog,self.accepted_count-self.processed_count)
            self.scans.append((ns,points))
            self.last_cb=after

    def observe_imu(self,message):
        ns=message.header.stamp.to_nsec()
        if ns<self.imu_start:return
        a,w=message.linear_acceleration,message.angular_velocity
        accel=(self.imu_rotation@[a.x,a.y,a.z])*self.imu_scale
        gyro=self.imu_rotation@[w.x,w.y,w.z]
        with self.lock:
            self.imu.append((ns,(*accel,*gyro)))
            self.last_cb=time.monotonic()

    def publish_cloud(self,name,points,ns):
        if not self.graphics:return
        start=time.monotonic_ns()
        super().publish_cloud(name,points,ns)
        self.visual_ms+=(time.monotonic_ns()-start)/1e6

    def publish_state(self,index,entry,status):
        if not self.graphics:return
        start=time.monotonic_ns()
        super().publish_state(index,entry,status)
        self.visual_ms+=(time.monotonic_ns()-start)/1e6

    def published(self):
        before=self.processed_count
        start=time.monotonic_ns()
        self.visual_ms=0.
        super().published()
        if self.stage_file and self.processed_count>before:
            stamp=self.path.poses[-1].header.stamp.to_nsec()
            self.stage.writerow([stamp,"output_dispatch",(time.monotonic_ns()-start)/1e6,self.transport])
            self.stage.writerow([stamp,"visualization_publish",self.visual_ms,self.transport])
        for entry in self.path.poses[before:self.processed_count]:
            handle=self.memory.pop(entry.header.stamp.to_nsec(),None)
            if handle is not None:os.close(handle)

    def loop(self):
        start_wall=time.monotonic()
        fed=0
        finalized=False
        while not rospy.is_shutdown():
            self.published()
            if self.engine.poll() is not None:
                self.published()
                rospy.loginfo("T11 processed %d scans",len(self.path.poses))
                parent=resource.getrusage(resource.RUSAGE_SELF)
                child=resource.getrusage(resource.RUSAGE_CHILDREN)
                age=time.monotonic()-start_wall
                cpu=parent.ru_utime+parent.ru_stime+child.ru_utime+child.ru_stime
                (self.root/"resources.json").write_text(json.dumps({
                    "bridge_cpu_s":parent.ru_utime+parent.ru_stime,
                    "child_cpu_s":child.ru_utime+child.ru_stime,
                    "cpu_percent_processes_over_loop_wall":100*cpu/age,
                    "bridge_peak_rss_kib":parent.ru_maxrss,
                    "child_peak_rss_kib":child.ru_maxrss,
                },indent=2)+"\n")
                if self.engine.returncode:
                    raise RuntimeError(f"causal core exited {self.engine.returncode}")
                return
            with self.lock:
                final=self.stop_count>0 and self.seen==self.stop_count and time.monotonic()-self.last_cb>.25
                ready=bool(self.scans) and (final or (self.imu and self.imu[-1][0]>self.scans[0][0]))
                if ready:
                    ns,points=self.scans.popleft()
                    send=[]
                    while self.imu and self.imu[0][0]<=ns:send.append(self.imu.popleft())
                    if self.imu:send.append(self.imu[0])
            if ready:
                start=time.monotonic_ns()
                if self.transport=="memory":
                    handle=os.memfd_create(f"t11_scan_{fed:04}",os.MFD_CLOEXEC)
                    file=Path(f"/proc/{os.getpid()}/fd/{handle}")
                    self.memory[ns]=handle
                else:file=self.ins/f"scan_{fed:04}.pcd"
                self.write_scan(file,points)
                if self.graphics:self.scan_by_ns[ns]=file
                self.stage.writerow([ns,"point_conversion",self.convert_times.pop(ns),self.transport])
                self.stage.writerow([ns,"pcd_write",(time.monotonic_ns()-start)/1e6,self.transport])
                start=time.monotonic_ns()
                for stamp,imu in send:
                    if stamp>self.last_imu_written and (not self.stop_count or fed+1<self.stop_count or stamp<=ns):
                        print(stamp,*imu,file=self.imuf)
                        self.last_imu_written=stamp
                print(ns,str(file) if self.transport=="memory" else file.name,file=self.sf)
                self.stage.writerow([ns,"bridge_pipe",(time.monotonic_ns()-start)/1e6,self.transport])
                fed+=1
            if final and not self.scans and not finalized:
                self.sf.close();self.imuf.close()
                finalized=True
            time.sleep(.02)


if __name__=="__main__":
    rospy.init_node("r4_live")
    node=Live()
    node.loop()
    rospy.spin()
