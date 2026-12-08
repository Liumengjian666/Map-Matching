"""Audit public Boreas object availability and geometry extent without alignment."""
from pathlib import Path
import json
import sys
import concurrent.futures
import xml.etree.ElementTree as ET

import numpy as np
import requests
from scipy.spatial import cKDTree

base = 'https://boreas.s3.amazonaws.com'
seqs = ('boreas-2020-12-18-13-44', 'boreas-2021-04-08-12-44')
root = Path(sys.argv[1])
root.mkdir(exist_ok=True)
def query(seq):
    params = dict(prefix=seq+'/lidar/', **{'list-type':2})
    count = size = 0
    first = None
    while True:
        r = requests.get(base, params=params, timeout=16)
        r.raise_for_status()
        xml = ET.fromstring(r.content)
        for item in xml.findall('{*}Contents'):
            key, n = item.find('{*}Key').text, int(item.find('{*}Size').text)
            if not key.endswith('.bin'):
                continue
            if first is None:
                first = key
            count += 1
            size += n
        token = xml.find('{*}NextContinuationToken')
        if token is None:
            break
        params['continuation-token'] = token.text
    assert first is not None
    r = requests.get(base+'/'+first, timeout=30)
    r.raise_for_status()
    data = np.frombuffer(r.content, dtype='<f4').reshape(-1,6)
    (root/(seq+'_example.bin')).write_bytes(r.content)
    return dict(seq=seq, lidar_files=count, lidar_bytes=size, sample=first, sample_points=len(data),
                raw_point_time_s_min=float(data[:, 5].min()),raw_point_time_s_max=float(data[:, 5].max()))
with concurrent.futures.ThreadPoolExecutor(2) as pool:
    assets = list(pool.map(query, seqs))
rows = [np.loadtxt(root/(s+'_lidar_poses.csv'), delimiter=',', skiprows=1) for s in seqs]
d, _ = cKDTree(rows[0][:,1:3]).query(rows[1][:,1:3])
imu = np.loadtxt(root/'boreas_apr_imu_raw.csv', delimiter=',', skiprows=1)
print(json.dumps(dict(assets=assets, raw_imu_samples=len(imu), raw_imu_Hz=1/np.median(np.diff(imu[:,0])),
    raw_imu_spacing_p95_s=np.percentile(np.diff(imu[:,0]),95),
    pose_rows=[len(a) for a in rows], pose_duration_s=[(a[-1,0]-a[0,0])/1e6 for a in rows],
    xy_distance_to_mapping_vehicle_trajectory_m=dict(median=float(np.median(d)),p95=float(np.percentile(d,95)),
    maximum=float(d.max()),within_20_m=float(np.mean(d<=20))),
    calibrated_lidar_to_applanix_file_equal=(root/(seqs[0]+'_T_applanix_lidar.txt')).read_bytes()==
        (root/(seqs[1]+'_T_applanix_lidar.txt')).read_bytes()),indent=2))
