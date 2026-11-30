import csv, gzip, io, math, tarfile
from pathlib import Path
import numpy as np
from surface import pcd
root=Path(__file__).resolve().parents[2]
run=root/'run/r4'
out=root/'docs/p64_r3_q11_r4_map_guided_fine_geometry'
def read(p):
    return list(csv.DictReader(p.open()))
online=read(run/'live_verified/track/trajectory.csv')
offline=read(run/'refit/C/trajectory.csv')
assert len(online)==len(offline)==100
with (out/'ROS1_REPLAY_RECEIPT.csv').open('w') as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow(['frame','stamp_ns','translation_delta_m','max_state_matrix_element_delta','updates'])
    for a,b in zip(online,offline):
        assert a['stamp_ns']==b['stamp_ns'] and a['updates']==b['updates']
        delta=[float(a[k])-float(b[k]) for k in a if k.startswith('state')]
        w.writerow([a['frame'],a['stamp_ns'],math.hypot(*(float(a[f'state{i}3'])-float(b[f'state{i}3']) for i in range(3))),max(abs(x) for x in delta),a['updates']])
witness=run/'witness'
witness.mkdir(exist_ok=True)
z=np.load(run/'tiles_refit/platform_west_expanded_035.npz')
pcd(witness/'map_detail_proposals.pcd', z['p'][z['detail']])
files={}
for case,base in [('f55_original_C',run/'short/C/r2_55'),('f84_ros_C',run/'live_verified/track/r2_84'),('f55_direction_F',run/'quota/F/r2_55')]:
    for name in ('slots.tsv','pred.tsv','axis.tsv','base.txt','matches_scan.pcd','matches_map.pcd','strong.pcd','retained.pcd','removed.pcd','pairwise.csv','summary.csv'):
        path=base/name
        if path.is_file():
            files[case+'/'+name]=path
files['map_detail_proposals.pcd']=witness/'map_detail_proposals.pcd'
with (out/'hilti_evidence.tar.gz').open('wb') as o:
    with gzip.GzipFile(filename='',fileobj=o,mode='wb',mtime=0) as gz:
        with tarfile.open(fileobj=gz,mode='w') as tar:
            for n,p in sorted(files.items()):
                b=p.read_bytes()
                a=tarfile.TarInfo(n)
                a.size=len(b)
                tar.addfile(a,io.BytesIO(b))
p=out/'PHYSICAL_STRUCTURE_CORRESPONDENCES.csv'
rows=read(p)
by={}
for r in rows:
    by.setdefault((r['case'],r['scale'],r['query']),[]).append(r)
with (out/(p.name+'.gz')).open('wb') as dest:
    with gzip.GzipFile(filename='',fileobj=dest,mode='wb',mtime=0) as gz:
        gz.write(p.read_bytes())
with p.open('w') as f:
    w=csv.DictWriter(f,fieldnames=list(rows[0])+['archive_group_rows','csv_sampling_stride'],lineterminator="\n")
    w.writeheader()
    for g in by.values():
        stride=max(1,math.ceil(len(g)/120))
        w.writerows(dict(r, archive_group_rows=len(g),csv_sampling_stride=stride) for r in g[::stride])
