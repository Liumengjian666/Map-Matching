"""Bounded official archive-directory probes for missing Newer College split zips."""
from concurrent.futures import ThreadPoolExecutor
import io
import json
from pathlib import Path
import re
import sys
import zipfile

import requests

archive=Path(sys.argv[1])
second=Path(sys.argv[2])
report=Path(sys.argv[3])
manifest=json.loads((archive/'download_status.json').read_text())
download={}
for values in manifest.values():
    if not isinstance(values,dict):
        continue
    for name,record in values.items():
        if name.startswith('downloads/ouster_scan-'):
            download[Path(name).name]=record

def inventory(names):
    times=[]
    for name in names:
        token=re.match(r'cloud_(\d+)_(\d+)',Path(name).name)
        if token:
            sec,nsec=map(int,token.groups())
            times.append(sec*10**9+nsec)
    return set(times)

def probe(item):
    name,record=item
    present=archive/'downloads'/name
    if present.is_file():
        with zipfile.ZipFile(present) as z:
            ts=inventory(z.namelist())
        source='local_central_directory'
    else:
        url='https://drive.usercontent.google.com/download'
        head={'Range':'bytes=-524288'}
        with requests.get(url,params=dict(id=record['drive_id'],export='download',confirm='t'),
                          headers=head,timeout=(8,30),stream=True) as r:
            status=r.status_code
            if status!=206:
                return name,dict(status=f'HTTP_{status}',bytes=record['bytes']),set()
            with zipfile.ZipFile(io.BytesIO(r.content)) as z:
                ts=inventory(z.namelist())
        source='official_HTTP_206_central_directory'
    return name,dict(status=source,bytes=record['bytes'],entries=len(ts),
                     first=min(ts) if ts else None,last=max(ts) if ts else None),ts

def safe_probe(item):
    try:
        return probe(item)
    except (requests.RequestException,ValueError,zipfile.BadZipFile) as e:
        return item[0],dict(status=str(e),bytes=item[1]['bytes']),set()

with ThreadPoolExecutor(4) as pool:
    parts=list(pool.map(safe_probe,sorted(download.items())))
standalone=inventory((archive/'01_short_experiment').rglob('cloud_*.pcd')) | inventory(second.rglob('cloud_*.pcd'))
local=set(standalone)
full=set(standalone)
for _,stats,times in parts:
    full|=times
    if stats['status']=='local_central_directory':
        local|=times
gaps=[(b-a)/1e9 for a,b in zip(sorted(local),sorted(local)[1:])]
missing=sorted(full-local)
result=dict(archive_parts={k:v for k,v,_ in parts},local_unique=len(local),
            local_gaps_gt_200ms=sum(g>.2 for g in gaps),local_largest_gap_s=max(gaps),
            recoverable_missing=len(missing),known_archive_scan_times=len(full),
            absent_part_bytes=sum(v['bytes'] for _,v,_ in parts if v['status']!='local_central_directory'))
report.write_text(json.dumps(result,indent=2)+'\n')
report.with_suffix('.missing_ns.txt').write_text(''.join(str(t)+'\n' for t in missing))
print(json.dumps(result,indent=2))
