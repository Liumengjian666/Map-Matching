"""Mirror only manifest-selected Boreas LiDAR frames, with size-checked atomic writes."""
import concurrent.futures
import csv
import hashlib
import os
from pathlib import Path
import shutil
import sys
import threading
import time
import xml.etree.ElementTree as ET

import requests

WINTER = 'boreas-2020-12-18-13-44'
SPRING = 'boreas-2021-04-08-12-44'
BASE = 'https://boreas.s3.amazonaws.com'

def list_objects(seq):
    params = {'list-type': '2', 'prefix': seq + '/lidar/'}
    while True:
        r = requests.get(BASE, params=params, timeout=35)
        r.raise_for_status()
        xml = ET.fromstring(r.content)
        for node in xml.findall('{*}Contents'):
            key = node.findtext('{*}Key')
            if key.endswith('.bin'):
                yield int(Path(key).stem), key, int(node.findtext('{*}Size')), node.findtext('{*}ETag').strip('"')
        token = xml.findtext('{*}NextContinuationToken')
        if not token:
            return
        params['continuation-token'] = token

def make_manifest(cache, metadata):
    all_rows = []
    for seq, stride in [(WINTER, 10), (SPRING, 1)]:
        objects = {row[0]: row for row in list_objects(seq)}
        with (metadata / (seq+'_lidar_poses.csv')).open() as stream:
            rows = [int(r['GPSTime']) for r in csv.DictReader(stream)]
        if len(rows) != len(objects) or set(rows) != set(objects):
            raise ValueError(f'Official poses and objects disagree for {seq}')
        all_rows += [(seq, *objects[ts]) for ts in rows[::stride]]
    path = cache/'objects.tsv'
    with path.open('w') as stream:
        csv.writer(stream, delimiter='\t', lineterminator='\n').writerows(all_rows)
    return all_rows

def download(cache, metadata, rows, workers):
    local = threading.local()
    write_lock = threading.Lock()

    def one(row):
        seq, stamp, key, size, etag = row
        name = f'{stamp}.bin'
        dest = cache/seq/name
        if dest.exists() and dest.stat().st_size == size:
            return 0
        old = metadata/seq/name
        tmp = dest.with_suffix('.partial')
        if old.exists() and old.stat().st_size == size:
            data = old.read_bytes()
        else:
            if not hasattr(local,'session'):
                local.session = requests.Session()
            have = tmp.read_bytes() if tmp.exists() else b''
            if len(have)>=size:
                have = b''
            for attempt in range(4):
                try:
                    headers = {'Range': f'bytes={len(have)}-'} if have else {}
                    with local.session.get(BASE+'/'+key, headers=headers, timeout=(12,50)) as response:
                        response.raise_for_status()
                        if response.headers.get('ETag','').strip('"') != etag:
                            raise IOError('ETag mismatch')
                        if have and response.status_code!=206:
                            raise IOError('range request not honored')
                        data = have+response.content
                    if len(data)!=size:
                        raise IOError('size mismatch')
                    break
                except (requests.RequestException, OSError):
                    if attempt == 3:
                        raise
                    time.sleep(attempt+1)
        if '-' not in etag and hashlib.md5(data).hexdigest()!=etag:
            raise IOError(f'object digest mismatch {key}')
        with write_lock:
            tmp.write_bytes(data)
            os.replace(tmp,dest)
        return size

    begin = time.monotonic()
    for seq in (WINTER,SPRING):
        (cache/seq).mkdir(exist_ok=True)
    # Start winter and earliest spring simultaneously, then consume spring in scan order.
    winter = [r for r in rows if r[0]==WINTER]
    spring = [r for r in rows if r[0]==SPRING]
    first = 193
    pending = spring[:first]+winter+spring[first:]
    total = 0
    failures = []
    with concurrent.futures.ThreadPoolExecutor(workers) as pool:
        futures = {pool.submit(one,row):row for row in pending}
        for n,f in enumerate(concurrent.futures.as_completed(futures),1):
            try:
                total += f.result()
            except (OSError, requests.RequestException) as e:
                failures.append(futures[f][2])
                print('ERROR',failures[-1],str(e),flush=True)
            if n % 100 == 0 or n==len(rows):
                print('PROGRESS',n,len(rows),total,round(time.monotonic()-begin,1),flush=True)
    if failures:
        raise RuntimeError(f'{len(failures)} missing objects; restart to resume')

if __name__ == '__main__':
    cache, metadata = map(Path,sys.argv[1:3])
    cache.mkdir(parents=True,exist_ok=True)
    manifest = cache/'objects.tsv'
    if manifest.exists():
        with manifest.open() as f:
            rows=[(seq,int(stamp),key,int(size),etag) for seq,stamp,key,size,etag in csv.reader(f,delimiter='\t')]
    else:
        rows = make_manifest(cache,metadata)
    for seq in (WINTER,SPRING):
        part = [r for r in rows if r[0]==seq]
        print('MANIFEST',seq,len(part),sum(r[3] for r in part),flush=True)
    print('FREE_BYTES',shutil.disk_usage(cache).free,flush=True)
    download(cache,metadata,rows,int(sys.argv[3]) if len(sys.argv)>3 else 24)
