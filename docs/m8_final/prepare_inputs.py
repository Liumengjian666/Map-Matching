"""Export only the LiDAR and IMU allowed for replay. This program never reads GT."""
import hashlib
import json
from pathlib import Path
import sys
import numpy as np
import rosbag

src,out=map(Path,sys.argv[1:])
out.mkdir(parents=True,exist_ok=False)
lidar='/eve/lidar3d'
imu='/eve/livox/imu'
stamps=[]
measurements=[]
first=None
prefix_start=None
last_prefix=None
layout=np.dtype({'names':['x','y','z','intensity'],'formats':['<f4']*4,'offsets':[0,4,8,12],'itemsize':26})

def cloud(name,xyz):
    n=len(xyz)
    header=(f'VERSION .7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n'
            f'WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n')
    (out/name).write_bytes(header.encode()+xyz.astype('<f4',copy=False).tobytes())

with rosbag.Bag(str(src)) as bag:
    for topic,msg,_ in bag.read_messages(topics=[lidar,imu]):
        ns=msg.header.stamp.to_nsec()
        if topic==imu:
            assert msg.header.frame_id=='livox_frame'
            a,w=msg.linear_acceleration,msg.angular_velocity
            measurements.append([ns,9.80665*a.x,9.80665*a.y,9.80665*a.z,w.x,w.y,w.z])
            continue
        assert msg.header.frame_id=='eve/lidar3d' and msg.point_step==26 and not msg.is_bigendian
        assert [(f.name,f.offset,f.datatype,f.count) for f in msg.fields][:4]==[(n,4*i,7,1) for i,n in enumerate(layout.names)]
        raw=np.frombuffer(msg.data,dtype=layout)
        xyz=np.column_stack([raw[n] for n in layout.names])
        xyz=xyz[np.isfinite(xyz).all(axis=1)&((xyz[:,:3]**2).sum(1)>.04)]
        if first is None:
            first=ns
            prefix_start=xyz.copy()
        if ns<=first+1000000000:
            last_prefix=(ns,xyz.copy())
        else:
            name=f'scan_{len(stamps):04d}.pcd'
            cloud(name,xyz)
            stamps.append((ns,name))
assert first is not None and last_prefix is not None and len(stamps)>100
assert all(x[0]<y[0] for x,y in zip(stamps,stamps[1:]))
assert all(x[0]<y[0] for x,y in zip(measurements,measurements[1:]))
anchor=last_prefix[0]
window=np.asarray([x[1:] for x in measurements if first<=x[0]<=anchor])
assert len(window)>=100 and abs(np.linalg.norm(window[:,:3].mean(axis=0))-9.80665)<.4
worst_gyro=window[np.argmax(np.linalg.norm(window[:,3:],axis=1)),3:]
cloud('startup_check.pcd',prefix_start)
cloud('bootstrap.pcd',last_prefix[1])
(out/'gravity.tsv').write_text(' '.join(map(str,np.r_[window[:,:3].mean(axis=0),worst_gyro]))+'\n')
(out/'scans.tsv').write_text(''.join(f'{ns}\t{name}\n' for ns,name in stamps))
# The unchanged UKF constructor supplies nominal zero velocity, biases and its fixed P.
# Its first IMU call sets prev_stamp; pin that call to the actual anchor using the last causal held sample.
at_anchor=[x for x in measurements if x[0]<=anchor][-1]
active=[[anchor,*at_anchor[1:]]]+[x for x in measurements if anchor<x[0]<=stamps[-1][0]]
(out/'imu.tsv').write_text(''.join('\t'.join(map(str,x))+'\n' for x in active))
receipt=dict(first_raw_scan=first,bootstrap_scan=anchor,first_test_scan=stamps[0][0],last_test_scan=stamps[-1][0],
             scans=len(stamps),initial_imu_samples=len(window),replay_imu_samples=len(active),initial_stamp_set_from_ns=at_anchor[0],
             imu_units='m/s^2,rad/s',online_ground_truth=False,pointtime='frozen IILABS header-stamped replay, no per-return deskew',
             scan_manifest_sha256=hashlib.sha256((out/'scans.tsv').read_bytes()).hexdigest())
(out/'sensor_receipt.json').write_text(json.dumps(receipt,indent=2)+'\n')
print(json.dumps(receipt,indent=2))
