"""Fetch only the preregistered Boreas qualification prefix and winter ROI frames."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import sys

import numpy as np
import requests

root = Path(sys.argv[1])
winter, spring = ('boreas-2020-12-18-13-44','boreas-2021-04-08-12-44')
poses = lambda s: np.loadtxt(root/(s+'_lidar_poses.csv'), delimiter=',', skiprows=1)
w, s = poses(winter), poses(spring)
w = w[::10]
w = w[np.linalg.norm(w[:,1:3]-w[0,1:3],axis=1)<=150]
s = s[s[:,0]-s[0,0]<20_000_000]
def fetch(task):
    seq, ns = task
    name = f'{int(ns)}.bin'
    out = root/seq/name
    if out.exists() and out.stat().st_size > 1000000 and out.stat().st_size%24==0:
        return
    url = f'https://boreas.s3.amazonaws.com/{seq}/lidar/{name}'
    response = requests.get(url,timeout=40)
    response.raise_for_status()
    assert len(response.content)%24==0 and len(response.content)>1000000
    out.write_bytes(response.content)
for seq, rows in ((winter,w),(spring,s)):
    if len(sys.argv)>2 and seq != sys.argv[2]:
        continue
    (root/seq).mkdir(exist_ok=True)
    np.savetxt(root/(seq+'_prefix_ids.txt'), rows[:,0].astype(np.int64),fmt='%d')
    with ThreadPoolExecutor(12) as pool:
        list(pool.map(fetch, [(seq,t) for t in rows[:,0]]))
    print(seq,len(rows),flush=True)
