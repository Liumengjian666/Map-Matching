"""Build only a winter ROI and serialize the April qualification prefix.

The query uses the first official pose exactly once. Mid-scan motion during
April replay is uncompensated in this frozen backend adapter.
"""
from pathlib import Path
import sys
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

root, out = map(Path, sys.argv[1:3])
wseq, sseq = ('boreas-2020-12-18-13-44','boreas-2021-04-08-12-44')
out.mkdir(parents=True, exist_ok=True)

def load(seq):
    p = np.loadtxt(root/(seq+'_lidar_poses.csv'), delimiter=',', skiprows=1)
    # pyboreas yawPitchRollToRot = Rx(-roll) Ry(-pitch) Rz(-heading).
    r = Rotation.from_euler('XYZ', -p[:,7:10])
    ids = np.atleast_1d(np.loadtxt(root/(seq+'_prefix_ids.txt'),dtype=np.int64))
    return p,r,np.searchsorted(p[:,0],ids)

def cloud(seq, t):
    xyzir = np.fromfile(root/seq/f'{int(t)}.bin',dtype='<f4').reshape(-1,6)
    xyz = xyzir[:,:3]
    d2 = np.einsum('ij,ij->i',xyz,xyz)
    return xyzir[np.isfinite(xyzir).all(axis=1)&(d2>=4)&(d2<=40**2)]

def save(path, data):
    n = len(data)
    header = (f'VERSION .7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n'
              f'WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n')
    path.write_bytes(header.encode()+np.asarray(data,dtype='<f4').tobytes())

if not (out/'map.pcd').exists():
    w, wr, wi = load(wseq)
    t = (w[:,0]-w[0,0])*1e-6
    slerp = Slerp(t,wr)
    # Retain the first independent winter measurement in each occupied voxel.
    observed = {}
    for idx in wi:
        p = cloud(wseq,w[idx,0])[::3]
        q = np.clip(t[idx]+p[:,5], t[0], t[-1])
        x = slerp(q).apply(p[:,:3])
        x += np.column_stack([np.interp(q,t,col) for col in w[:,1:4].T])
        v = np.floor(x/.25).astype(np.int32)
        _, first = np.unique(v, axis=0,return_index=True)
        for key, value in zip(v[first],np.column_stack((x[first],p[first,3]))):
            observed.setdefault(tuple(key),value)
    save(out/'map.pcd', np.array(list(observed.values())))
    print('winter_scans',len(wi),'map_points',len(observed))
if len(sys.argv)>3 and sys.argv[3]=='map-only':
    sys.exit(0)

s,sr,si = load(sseq)
seed = si[0]
assert seed==0
pose = s[seed,1:4]
np.savetxt(out/'anchor.tsv',[np.r_[pose,0.,sr[seed].as_quat()]],fmt='%.17g')
imu = np.loadtxt(root/'boreas_apr_imu_raw.csv',delimiter=',',skiprows=1)
# The 2Fast-2Lamaa legacy launch defines T_rawIMU_lidar via an
# axis-angle rotation and translation (source fbeb70b3, calib fields).
# Validate that it agrees with the published dataset's distinct navigation
# origin convention before rotating the raw IMU.
rig = np.loadtxt(root/(sseq+'_T_applanix_lidar.txt'))
raw_to_lidar = Rotation.from_rotvec([1.26266795,-2.8766776,0]).as_matrix().T
nav_from_raw = np.array([[0,-1,0],[-1,0,0],[0,0,-1]],dtype=float)
np.testing.assert_allclose(rig[:3,:3] @ raw_to_lidar, nav_from_raw, atol=1e-7)
np.testing.assert_allclose(nav_from_raw @ np.array([0.,0.,-.13]),rig[:3,3],atol=1e-7)
# The frozen tracker predicts the LiDAR origin. Apply rigid-body lever arm
# acceleration with a backward difference, using only available IMU samples.
a, g = imu[:,[6,5,4]] @ raw_to_lidar.T, imu[:,[3,2,1]] @ raw_to_lidar.T
lever = rig[:3,:3].T @ rig[:3,3]
dt = np.diff(imu[:,0])
assert (dt>0).all()
alpha = np.vstack((np.zeros((1,3)), np.diff(g,axis=0)/dt[:,None]))
a += np.cross(alpha,lever) + np.cross(g,np.cross(g,lever))
ts = np.rint(imu[:,0]*1e9).astype(np.int64)
start, stop = (int(s[si[i],0])*1000 for i in (0,-1))
seed_sample = np.searchsorted(ts,start,side='right')-1
assert 0<=start-ts[seed_sample]<=10_000_000
static = (ts>=start-500_000_000)&(ts<=start)
assert static.sum()>=95
world_gravity_check = sr[seed].apply(a[static].mean(axis=0))
assert np.linalg.norm(world_gravity_check-np.array([0.,0.,9.80665]))<.6, world_gravity_check
valid = np.r_[seed_sample,np.flatnonzero((ts>start)&(ts<=stop))]
with (out/'imu.tsv').open('w') as f:
    for i in valid:
        print(max(ts[i],start),*a[i],*g[i],file=f)
with (out/'scans.tsv').open('w') as f:
    for idx in si:
        stamp = int(s[idx,0])
        name = f'{stamp}.pcd'
        save(out/name,cloud(sseq,stamp)[:,:4])
        print(stamp*1000,name,file=f)
print('spring_scans',len(si),'seed_world_acceleration',world_gravity_check.tolist(),'initial_imu_lag_ms',(start-ts[seed_sample])/1e6)
