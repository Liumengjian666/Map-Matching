#!/usr/bin/env python3
"""Publish timestamp-matched M2 and M3 diagnosis from the live native localizer."""
import csv
import importlib.util
from pathlib import Path
import time

from geometry_msgs.msg import Point
from sensor_msgs.msg import PointCloud2
from sensor_msgs import point_cloud2
from tf.transformations import quaternion_matrix
from visualization_msgs.msg import Marker, MarkerArray
import numpy as np
import rospkg
import rospy

upstream=Path(rospkg.RosPack().get_path("p64_t12_replay"))/"live_enwide.py"
spec=importlib.util.spec_from_file_location("m2_frozen_enwide",upstream)
enwide=importlib.util.module_from_spec(spec)
spec.loader.exec_module(enwide)


class Live(enwide.t11.Live):
    def __init__(self):
        self.m2_enabled=rospy.get_param("~m2_enabled",True)
        self.reader_m2=None
        self.reader_m3=None
        self.m3_enabled=rospy.get_param("~m3_enabled", True)
        super().__init__()
        self.m2_pub=rospy.Publisher("~m2_subspace",MarkerArray,queue_size=1)
        self.class_pubs=[rospy.Publisher("~"+name,PointCloud2,queue_size=1)
                         for name in ("m3_base","m3_detail","m3_unknown")]
        self.m3_timing=(self.track.parent/"structure_publication.csv").open("w")
        self.m3_timing.write("stamp_ns,base,detail,unknown,serialization_publish_ms\n")

    def published(self):
        previous=self.processed_count
        super().published()
        if not self.m2_enabled or previous==self.processed_count:
            return
        if self.reader_m2 is None:
            self.stream_m2=(self.track/"m2.csv").open()
            self.reader_m2=csv.DictReader(self.stream_m2)
        for entry in self.path.poses[previous:self.processed_count]:
            row=next(self.reader_m2)
            stamp=entry.header.stamp.to_nsec()
            if stamp!=int(row["stamp_ns"]) or row["stage"]!="PRE":
                raise RuntimeError("M2 diagnostics and pose stamps differ")
            array=MarkerArray()
            p=entry.pose.position
            text=Marker(header=entry.header,ns="quality",id=0,type=Marker.TEXT_VIEW_FACING,action=Marker.ADD)
            text.pose.position.x,text.pose.position.y,text.pose.position.z=p.x,p.y,p.z+.64
            text.pose.orientation.w=1.
            text.color.r=text.color.g=text.color.b=text.color.a=1.
            text.scale.z=.22
            lam=np.fromstring(row["t_eigen"],sep=";")
            text.text=(f'{row["state"]}   joint {row["joint_dim"]}  T {row["t_dim"]}  R {row["r_dim"]}\n'
                       f'T/R reliability {float(row["t_reliability"]):.2f}/{float(row["r_reliability"]):.2f}  '
                       f'hits {row["hits"]}  λTmin {lam[0]:.2f}')
            array.markers.append(text)
            for axis,color in (("t",(0.,.9,1.)),("r",(1.,.5,.1))):
                rank=int(row[f"{axis}_dim"])
                projector=np.fromstring(row[f"{axis}_projector"],sep=";").reshape(3,3)
                values,vectors=np.linalg.eigh(projector)
                for j in range(3):
                    arrow=Marker(header=entry.header,ns=f"{axis}_basis",id=j,type=Marker.ARROW)
                    if j>=rank or rank>=3 or int(row[f"{axis}_ambiguous"]) or values[2-j]<.5:
                        arrow.action=Marker.DELETE
                    else:
                        arrow.action=Marker.ADD
                        origin=np.array([p.x,p.y,p.z+(.28 if axis=="r" else 0.)])
                        offset=vectors[:,2-j]*.75
                        arrow.pose.orientation.w=1.
                        arrow.points=[Point(*(origin-offset)),Point(*(origin+offset))]
                        arrow.scale.x,arrow.scale.y,arrow.scale.z=.035,.09,.13
                        arrow.color.r,arrow.color.g,arrow.color.b=color
                        arrow.color.a=1.
                    array.markers.append(arrow)
            if self.m3_enabled:
                start=time.monotonic()
                if self.reader_m3 is None:
                    self.stream_m3=(self.track/"m3.csv").open()
                    self.reader_m3=csv.DictReader(self.stream_m3)
                classified=next(self.reader_m3)
                if stamp!=int(classified["stamp_ns"]):
                    raise RuntimeError("M3 diagnostics and pose stamps differ")
                quat=entry.pose.orientation
                rotation=quaternion_matrix((quat.x,quat.y,quat.z,quat.w))[:3,:3]
                translation=np.array([p.x,p.y,p.z])
                lengths=[]
                for kind,publisher in enumerate(self.class_pubs):
                    path=self.track/f"{stamp}_m3_{kind}.xyz"
                    points=np.fromfile(path,dtype="<f4").reshape(-1,3)
                    predicted=points@rotation.T+translation
                    publisher.publish(point_cloud2.create_cloud_xyz32(entry.header,predicted))
                    lengths.append(len(points))
                    path.unlink()
                text.text+=f'\nM3: {lengths[0]} base · {lengths[1]} detail · {lengths[2]} unknown'
                self.m3_timing.write(f"{stamp},{lengths[0]},{lengths[1]},{lengths[2]},{1000*(time.monotonic()-start):.5f}\n")
                self.m3_timing.flush()
            self.m2_pub.publish(array)


enwide.t11.Live=Live
enwide.main()
