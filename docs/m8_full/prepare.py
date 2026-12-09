"""Serialize Boreas full-route inputs using the R1 geometry and IMU conventions."""
import csv
import hashlib
import json
from pathlib import Path
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from fetch import WINTER, SPRING

def read_poses(metadata, seq):
    pose = np.loadtxt(metadata/(seq+'_lidar_poses.csv'),delimiter=',',skiprows=1)
    return pose, Rotation.from_euler('XYZ',-pose[:,7:10])

def wait_complete(path, size):
    deadline = time.monotonic()+1800
    while not path.exists() or path.stat().st_size!=size:
        if time.monotonic()>deadline:
            raise TimeoutError(f'No verified cached object {path}')
        time.sleep(.25)

def input_cloud(cache, row):
    seq, stamp, _, size, _ = row
    path = cache/seq/(stamp+'.bin')
    wait_complete(path,int(size))
    fields = np.fromfile(path,dtype='<f4').reshape(-1,6)
    xyz = fields[:,:3]
    distance_squared = np.einsum('ij,ij->i',xyz,xyz)
    return fields[np.isfinite(fields).all(axis=1)&(distance_squared>=4)&(distance_squared<=1600)]

def save_pcd(path, data):
    n = len(data)
    header = (f'VERSION .7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n'
              f'WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n')
    tmp = path.with_suffix('.partial')
    with tmp.open('wb') as f:
        f.write(header.encode())
        f.write(np.asarray(data,dtype='<f4').tobytes())
    tmp.replace(path)

def map_full(cache, metadata, output, rows):
    winter, rotation = read_poses(metadata,WINTER)
    base = (winter[:,0]-winter[0,0])*1e-6
    interpolate = Slerp(base,rotation)
    assert np.array_equal(winter[::10,0].astype(np.int64),[int(r[1]) for r in rows])
    points, keys = [], []
    for n,(row,i) in enumerate(zip(rows,range(0,len(winter),10)),1):
        cloud = input_cloud(cache,row)[::3]
        t = np.clip(base[i]+cloud[:,5],base[0],base[-1])
        xyz = interpolate(t).apply(cloud[:,:3])
        xyz += np.column_stack([np.interp(t,base,c) for c in winter[:,1:4].T])
        voxel = np.floor(xyz/.25).astype(np.int32)
        _, ix = np.unique(voxel,axis=0,return_index=True)
        pos = voxel[ix].astype(np.int64)+(1<<20)
        if np.any(pos<0) or np.any(pos>=1<<21):
            raise ValueError('ENU voxel key outside address range')
        keys.append((pos[:,0]<<42)|(pos[:,1]<<21)|pos[:,2])
        points.append(np.column_stack((xyz[ix],cloud[ix,3])).astype('<f4'))
        if n%100==0 or n==len(rows):
            print('MAPPED',n,len(rows),flush=True)
    _, first = np.unique(np.concatenate(keys),return_index=True)
    map_cloud = np.concatenate(points)[np.sort(first)]
    save_pcd(output/'map.pcd',map_cloud)
    stat = dict(winter_frames=len(rows), points=len(map_cloud),
                map_bytes=(output/'map.pcd').stat().st_size,
                bounding_box_m=[map_cloud[:,:3].min(axis=0).tolist(),map_cloud[:,:3].max(axis=0).tolist()],
                sha256=hashlib.file_digest((output/'map.pcd').open('rb'),'sha256').hexdigest()
                if hasattr(hashlib,'file_digest') else hashlib.sha256((output/'map.pcd').read_bytes()).hexdigest())
    (output/'map_receipt.json').write_text(json.dumps(stat,indent=2)+'\n')

def seed_and_imu(metadata, output, rows):
    receipt=output/'input_receipt.json'
    if receipt.is_file():
        # A streaming tracker may already be reading these exact manifests.
        existing=json.loads(receipt.read_text())
        with (output/'scans.tsv').open() as f:
            observed=[int(line.split()[0]) for line in f]
        expected=[int(row[1])*1000 for row in rows]
        if observed!=expected or existing['spring_frames']!=len(expected):
            raise ValueError('existing immutable input does not match the spring manifest')
        if not all((output/name).is_file() for name in ('imu.tsv','anchor.tsv')):
            raise ValueError('immutable input is missing a required file')
        return
    # Only the first pose row can enter the online input.
    first = np.loadtxt(metadata/(SPRING+'_lidar_poses.csv'),delimiter=',',skiprows=1,max_rows=1)
    r = Rotation.from_euler('XYZ',-first[7:10])
    assert int(first[0])==int(rows[0][1])
    np.savetxt(output/'anchor.tsv',[np.r_[first[1:4],0.,r.as_quat()]],fmt='%.17g')
    imu = np.loadtxt(metadata/'boreas_apr_imu_raw.csv',delimiter=',',skiprows=1)
    rig = np.loadtxt(metadata/(SPRING+'_T_applanix_lidar.txt'))
    raw_to_lidar = Rotation.from_rotvec([1.26266795,-2.8766776,0.]).as_matrix().T
    nav_from_raw = np.array([[0,-1,0],[-1,0,0],[0,0,-1]],dtype=float)
    np.testing.assert_allclose(rig[:3,:3]@raw_to_lidar,nav_from_raw,atol=1e-7)
    np.testing.assert_allclose(nav_from_raw@np.array([0.,0.,-.13]),rig[:3,3],atol=1e-7)
    a,g = imu[:,[6,5,4]]@raw_to_lidar.T,imu[:,[3,2,1]]@raw_to_lidar.T
    lever = rig[:3,:3].T@rig[:3,3]
    dt = np.diff(imu[:,0])
    assert (dt>0).all()
    alpha = np.vstack((np.zeros((1,3)),np.diff(g,axis=0)/dt[:,None]))
    a += np.cross(alpha,lever)+np.cross(g,np.cross(g,lever))
    ts = np.rint(imu[:,0]*1e9).astype(np.int64)
    start,stop = int(rows[0][1])*1000,int(rows[-1][1])*1000
    causal = np.searchsorted(ts,start,side='right')-1
    assert 0<=start-ts[causal]<=10_000_000 and stop<=ts[-1]
    static = (ts>=start-500_000_000)&(ts<=start)
    world = r.apply(a[static].mean(axis=0))
    assert static.sum()>=95 and np.linalg.norm(world-[0.,0.,9.80665])<.6
    valid = np.r_[causal,np.flatnonzero((ts>start)&(ts<=stop))]
    with (output/'imu.tsv').open('w') as f:
        for i in valid:
            print(max(ts[i],start),*a[i],*g[i],file=f)
    with (output/'scans.tsv').open('w') as f:
        for _,stamp,*_ in rows:
            print(int(stamp)*1000,stamp+'.pcd',file=f)
    result = dict(spring_frames=len(rows), imu_samples=len(valid), first_scan_ns=start,
                  last_scan_ns=stop, seed_imu_lag_ms=(start-ts[causal])/1e6, world_specific_force=world.tolist())
    pending=output/'input_receipt.pending'
    pending.write_text(json.dumps(result,indent=2)+'\n')
    pending.replace(receipt)

def scans_full(cache, metadata, output, rows):
    seed_and_imu(metadata,output,rows)
    for n,row in enumerate(rows,1):
        output_path = output/(row[1]+'.pcd')
        if not output_path.exists():
            save_pcd(output_path,input_cloud(cache,row)[:,:4])
        if n%100==0 or n==len(rows):
            print('DECODED',n,len(rows),flush=True)

if __name__=='__main__':
    cache, metadata, output = map(Path,sys.argv[1:4])
    task=sys.argv[4]
    if task not in ('map','scans'):
        raise ValueError('expected map or scans')
    output.mkdir(parents=True,exist_ok=True)
    with (cache/'objects.tsv').open() as f:
        rows=[r for r in csv.reader(f,delimiter='\t') if r[0]==(WINTER if task=='map' else SPRING)]
    assert len(rows)==(961 if task=='map' else 8866)
    (map_full if task=='map' else scans_full)(cache,metadata,output,rows)
