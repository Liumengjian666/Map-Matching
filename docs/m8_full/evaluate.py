"""Fixed-frame full-sequence metrics. The online runner never reads this module."""
import argparse
import csv
from decimal import Decimal
import gzip
import json
from pathlib import Path
import re

import numpy as np
from scipy.spatial.transform import Rotation


def read_reference(path,dataset):
    if dataset=='Boreas':
        x=np.loadtxt(path,delimiter=',',skiprows=1)
        return x[:,0].astype(np.int64)*1000,x[:,1:4],Rotation.from_euler('XYZ',-x[:,7:10]).as_matrix()
    with path.open() as f:
        rows=[line.split() for line in f if line.strip()]
    ts=np.array([int(Decimal(row[0])*1_000_000_000) for row in rows],dtype=np.int64)
    p=np.array([row[1:] for row in rows],dtype=float)
    return ts,p[:,:3],Rotation.from_quat(p[:,3:7]).as_matrix()

def nearest(target,query):
    high=np.clip(np.searchsorted(target,query),0,len(target)-1)
    low=np.maximum(0,high-1)
    return np.where(abs(target[high]-query)<abs(target[low]-query),high,low)

def losses(times,errors):
    indices=np.flatnonzero(errors>.5)
    gaps=np.flatnonzero((np.diff(indices)>1)|(np.diff(times[indices])>200_000_000))+1
    return [(int(times[g[0]]),int(times[g[-1]])) for g in np.split(indices,gaps)
            if len(g) and times[g[-1]]-times[g[0]]>=1_000_000_000]

def metrics(folder,expected,reference,dataset,map_bytes,out):
    log=Path(str(folder)+'.time.txt').read_text()
    x=list(csv.DictReader((folder/'trajectory.csv').open()))
    stamps=np.array([int(r['stamp_ns']) for r in x],dtype=np.int64)
    complete='Exit status: 0' in log and np.array_equal(stamps,expected)
    if not complete:
        raise ValueError(f'{folder} incomplete, count {len(stamps)} of {len(expected)}')
    pose=np.array([[float(r[f'state{i}{j}']) for i in range(4) for j in range(4)] for r in x]).reshape(-1,4,4)
    rt, rp, rr=reference
    ix=nearest(rt,stamps)
    tolerance=0 if dataset=='Boreas' else 5_000_000
    good=abs(rt[ix]-stamps)<=tolerance
    t,p,r=stamps[good],rp[ix[good]],rr[ix[good]]
    estimated=pose[good]
    e=np.linalg.norm(estimated[:,:3,3]-p,axis=1)
    assert np.isfinite(e).all()
    fail=losses(t,e)
    b=nearest(t,t+1_000_000_000)
    a=np.flatnonzero((b>np.arange(len(t)))&(abs(t[b]-t-1_000_000_000)<=60_000_000))
    b=b[a]
    rw=Rotation.from_matrix(r)
    qw=Rotation.from_matrix(estimated[:,:3,:3])
    q=estimated[:,:3,3]
    d=q[b]-q[a]; g=p[b]-p[a]
    rpe_pos=np.linalg.norm(d-g,axis=1)
    rpe=np.linalg.norm(qw[a].inv().apply(d)-rw[a].inv().apply(g),axis=1)
    angle=((rw[a].inv()*rw[b]).inv()*(qw[a].inv()*qw[b])).magnitude()*180/np.pi
    samples=list(csv.DictReader((folder/'sampling_timing.csv').open()))
    paths=list(csv.DictReader((folder/'t11_paths.csv').open()))
    waits=list(csv.DictReader((folder/'asset_wait.csv').open()))
    for stream in (samples,paths,waits):
        np.testing.assert_array_equal(stamps,[int(row['stamp_ns']) for row in stream])
    length=lambda seq,k:np.array([float(row[k]) for row in seq])
    points=length(samples,'actual_ndt_input')
    update=length(x,'updates').astype(int)
    assert (update<=1).all()
    total=length(x,'total_s')*1000
    core=total-length(paths,'load_ms')
    elapsed=0.
    for i in re.search(r'Elapsed \(wall clock\) time \(h:mm:ss or m:ss\): (\S+)',log)[1].split(':'):
        elapsed=60*elapsed+float(i)
    rss=int(re.search(r'Maximum resident set size \(kbytes\): (\d+)',log)[1])
    rms=lambda v:float(np.sqrt(np.mean(v*v))) if len(v) else None
    tag=f'{dataset}_{folder.name}'
    with gzip.open(out/(tag+'_trajectory.csv.gz'),'wt',newline='') as o:
        w=csv.writer(o,lineterminator='\n')
        w.writerow(['stamp_ns','x_m','y_m','z_m','qx','qy','qz','qw','reference_index','APE_m','actual_points','updates','core_ms','frame_ms'])
        error=np.full(len(stamps),np.nan);error[good]=e
        qi=Rotation.from_matrix(pose[:,:3,:3]).as_quat()
        indexes=np.where(good,ix,-1)
        w.writerows(zip(stamps,*pose[:,:3,3].T,*qi.T,indexes,error,points.astype(int),update,core,total))
    result=dict(dataset=dataset,method=folder.name,metric_scope='map_related_conditional' if dataset=='FusionPortable' else 'ENU_position_shared_IMU_reference',
                scans=len(stamps), reference_pairs=len(t), reference_coverage=len(t)/len(stamps),
                ATE_RMSE_m=rms(e), ATE_P95_m=np.percentile(e,95), max_m=e.max(), RPE_pairs=len(a),
                RPE_1s_m=rms(rpe), position_RPE_1s_m=rms(rpe_pos), RPE_1s_deg=rms(angle),
                severe_events=len(fail), first_severe_s=(fail[0][0]-stamps[0])/1e9 if fail else None,
                severe_duration_s=sum(hi-lo for lo,hi in fail)/1e9, map_updates=int(update.sum()),mean_points=points.mean(),
                mean_available_points=length(samples,'available').mean(), selection_median_ms=np.median(length(samples,'selection_ms')),
                optimization_and_update_median_ms=np.median(length(samples,'correct_ms')), core_median_ms=np.median(core),
                core_P95_ms=np.percentile(core,95), e2e_median_ms=np.median(total), e2e_P95_ms=np.percentile(total,95),
                e2e_max_ms=total.max(), offline_hz=len(stamps)/elapsed, peak_RSS_KiB=rss, map_bytes=map_bytes,
                source_wait_s=length(waits,'wait_ms').sum()/1000)
    (out/(tag+'_metrics.json')).write_text(json.dumps(result,indent=2)+'\n')
    return result

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('dataset',choices=['Boreas','FusionPortable'])
    for name in ('replay','map','reference','outputs','report'):
        p.add_argument(name,type=Path)
    p.add_argument('arms',nargs='+')
    a=p.parse_args()
    a.report.mkdir(exist_ok=True,parents=True)
    expected=np.loadtxt(a.replay/'scans.tsv',usecols=0,dtype=np.int64)
    truth=read_reference(a.reference,a.dataset)
    rows=[metrics(a.outputs/arm,expected,truth,a.dataset,a.map.stat().st_size,a.report) for arm in a.arms]
    with (a.report/(a.dataset+'_RESULTS.csv')).open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n')
        w.writeheader()
        w.writerows(rows)
    print(json.dumps(rows,indent=2))
