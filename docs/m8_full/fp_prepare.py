"""Extract the official FP corridor once, without test trajectory fitting."""
import csv
from decimal import Decimal
import hashlib
import io
import json
import lzma
from pathlib import Path
import sys

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

root=Path(__file__).resolve().parents[2]
source=root/'docs/p64_r3_q11_r5_fusionportable_translational_degeneracy'
sys.path.insert(0,str(source))
sys.path.insert(0,str(root/'docs/p64_r3_q11_r5_t2_regional_objective_preservation'))
from audit_sensor_stream import BoundedMember
from filter_raw_rosbag import TYPES,messages
from prepare_prefix_replay import pointcloud_xyzi,write_pcd

archive,reference,map_path,out=map(Path,sys.argv[1:5])
probe = len(sys.argv)>5 and sys.argv[5]=='probe'
out.mkdir(parents=True,exist_ok=True)
extent=json.loads((root/'docs/p64_r3_q11_r5_t2_regional_objective_preservation/archive_member_audit.json').read_text())
assert archive.stat().st_size==extent['archive_bytes']
IMU='/os_cloud_node/imu/data_raw'
SCAN='/os_cloud_node/points'
with reference.open() as r:
    first_reference=r.readline().split()
ref_ns=int(Decimal(first_reference[0])*1_000_000_000)
first=np.array(first_reference[1:],dtype=float)
scan_stamps=[]
imu=[]
first_cloud=None
point_span=[]
scan_frame=''
imu_frame=''
with archive.open('rb') as f, (out/'scans.tsv').open('w') as manifest:
    bounded=BoundedMember(f,extent['packed_from'],extent['packed_to_exclusive'])
    with lzma.LZMAFile(io.BufferedReader(bounded),format=lzma.FORMAT_RAW,
                      filters=[dict(id=lzma.FILTER_LZMA2,dict_size=1<<24)]) as body:
        for topic, dtype, _, _, payload in messages(body,(SCAN,IMU)):
            msg=TYPES[dtype]().deserialize(payload)
            t=msg.header.stamp.to_nsec()
            if topic==IMU:
                a,w=msg.linear_acceleration,msg.angular_velocity
                imu.append((t,a.x,a.y,a.z,w.x,w.y,w.z))
                imu_frame=msg.header.frame_id
            elif t>=ref_ns-5_000_000:
                if scan_stamps and t<=scan_stamps[-1]:
                    raise ValueError('non-increasing LiDAR time')
                xyz=pointcloud_xyzi(msg)
                if first_cloud is None:
                    first_cloud=xyz[::10,:3].copy()
                    scan_frame=msg.header.frame_id
                    fields={x.name:x for x in msg.fields}
                    if fields['t'].datatype!=6:
                        raise ValueError('point t is not uint32')
                    stamps=np.ndarray((msg.height,msg.width),dtype='>u4' if msg.is_bigendian else '<u4',
                                      buffer=msg.data,offset=fields['t'].offset,strides=(msg.row_step,msg.point_step))
                    point_span=[int(stamps[0].min()),int(stamps[0].max())]
                name=f'{t}.pcd'
                if not probe:
                    temporary=out/(name+'.partial')
                    write_pcd(temporary,xyz)
                    temporary.replace(out/name)
                    print(t,name,file=manifest)
                scan_stamps.append(t)
                if len(scan_stamps)%200==0:
                    print('DECODED',len(scan_stamps),flush=True)
                if probe and len(scan_stamps)>=10:
                    break
assert scan_stamps and abs(scan_stamps[0]-ref_ns)<=5_000_000
assert scan_frame in ('os_sensor','os_lidar') and imu_frame in ('os_imu','os_sensor')
first_scan=scan_stamps[0]
imu_stamps=np.array([x[0] for x in imu],dtype=np.int64)
assert np.all(np.diff(imu_stamps)>0)
first_imu=np.searchsorted(imu_stamps,first_scan,side='right')-1
assert 0<=first_scan-imu_stamps[first_imu]<=20_000_000
static=np.array([x[1:4] for x in imu if abs(x[0]-first_scan)<300_000_000])
rotation=Rotation.from_quat(first[3:7])
force=rotation.apply(static.mean(axis=0))
# Raw messages use SI. The on-board IMU axes are parallel to os_sensor.
assert abs(np.linalg.norm(force)-9.80665)<1.0 and np.linalg.norm(force[:2])<1.4
encoded=map_path.read_bytes()
offset=encoded.index(b'DATA binary\n')+len(b'DATA binary\n')
points=np.frombuffer(encoded[offset:],dtype='<f4').reshape(-1,4)[:,:3]
initial_world=rotation.apply(first_cloud)+first[:3]
distance=cKDTree(points).query(initial_world)[0]
assert np.mean(distance<1.0)>.8
data=dict(probe=probe,scans=len(scan_stamps),source_imu_samples=len(imu),first_scan_ns=first_scan,
          last_scan_ns=scan_stamps[-1],seed_reference_ns=ref_ns,scan_frame=scan_frame,imu_frame=imu_frame,
          seed_imu_lag_ms=(first_scan-imu_stamps[first_imu])/1e6,force_in_map_mps2=force.tolist(),
          initial_point_span_raw_ns=point_span,initial_point_support_1m=float(np.mean(distance<1.)),
          initial_point_nn_p95_m=float(np.percentile(distance,95)),
          map_sha256=hashlib.sha256(encoded).hexdigest())
print(json.dumps(data,indent=2),flush=True)
(out/'receipt.json').write_text(json.dumps(data,indent=2)+'\n')
if not probe:
    np.savetxt(out/'anchor.tsv',[np.r_[first[:3],0.,first[3:7]]],fmt='%.17g')
    with (out/'imu.tsv').open('w') as stream:
        for stamp,*values in imu[first_imu:]:
            if stamp>scan_stamps[-1]:
                break
            print(max(stamp,first_scan),*values,file=stream)
