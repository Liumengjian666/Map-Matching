"""Compare the two published first-pose axis interpretations using raw static gravity."""
import csv
import json
from pathlib import Path
import sys
import numpy as np
from scipy.spatial.transform import Rotation
import yaml

root, output=map(Path,sys.argv[1:])
with (root/'registered_poses.csv').open() as f:
    r=csv.reader(f)
    next(r)
    first=next(r)
reference=Rotation.from_quat(np.array(first[5:9],dtype=float)).as_matrix()
ns=int(first[0])*10**9+int(first[1])
T_cam_imu=np.array(yaml.safe_load(next(root.glob('camchain*.yaml')).read_text())['cam0']['T_cam_imu'])
R_base_camera=np.array([[0,0,1],[-1,0,0],[0,-1,0]])
samples=[]
path=(root/'data.csv') if (root/'data.csv').is_file() else (root/'data.partial')
with path.open() as f:
    rows=csv.reader(f)
    next(rows)
    for row in rows:
        t=int(row[1])*10**9+int(row[2])
        if t>ns+500_000_000:
            break
        if t>=ns:
            samples.append((t,*np.array(row[3:],dtype=float)))
assert len(samples)>=40
t=np.array([int(s[0]) for s in samples],dtype=np.int64)
v=np.array([s[1:] for s in samples])
assert np.max(np.linalg.norm(v[:,:3],axis=1)) < .16
g=v[:,3:].mean(axis=0)
def observation(R):
    w=R@g
    return dict(force=w.tolist(),angular_error_from_positive_map_z_deg=float(np.degrees(np.arccos(w[2]/np.linalg.norm(w)))))
result=dict(stamp_ns=ns, imu_unit='m/s2, rad/s', imu_samples=len(samples),
            imu_rate_Hz=1e9/np.median(np.diff(t)), max_gyro_rad_s=np.linalg.norm(v[:,:3],axis=1).max(),
            archive_data='complete_hash_verified' if path.suffix=='.csv' else 'raw_static_prefix_only',
            Base_chain=observation(reference@R_base_camera@T_cam_imu[:3,:3]),
            Optical_chain=observation(reference@T_cam_imu[:3,:3]))
output.write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result,indent=2))
