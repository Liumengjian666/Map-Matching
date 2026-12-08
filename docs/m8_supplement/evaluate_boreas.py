"""Position-authoritative Boreas short-window metrics in the published ENU frame."""
import csv
import re
import sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

root, out = map(Path,sys.argv[1:])
seq = 'boreas-2021-04-08-12-44'
data = np.loadtxt(root/'asset_probes'/f'{seq}_lidar_poses.csv',delimiter=',',skiprows=1)
ts = (data[:,0].astype(np.int64)*1000)
fields = tuple(csv.DictReader((out/'COMPARATIVE_RESULTS.csv').open()).fieldnames)
rows = []
for arm in ('A','GICP'):
    folder = root/'boreas_baselines'/f'short_{arm}'
    x = list(csv.DictReader((folder/'trajectory.csv').open()))
    timing = Path(str(folder)+'.time.txt').read_text()
    assert 'Exit status: 0' in timing
    t = np.array([int(row['stamp_ns']) for row in x],dtype=np.int64)
    np.testing.assert_array_equal(t, np.loadtxt(root/'boreas_short/scans.tsv',usecols=0,dtype=np.int64))
    i = np.searchsorted(ts,t)
    np.testing.assert_array_equal(ts[i],t)
    ref = data[i,1:4]
    ref_rot = Rotation.from_euler('XYZ',-data[i,7:10])
    pose = np.array([[float(row[f'state{j}{k}']) for j in range(4) for k in range(4)] for row in x]).reshape(-1,4,4)
    p, rot = pose[:,:3,3], Rotation.from_matrix(pose[:,:3,:3])
    e = np.linalg.norm(p-ref,axis=1)
    hi = np.minimum(np.searchsorted(t,t+1_000_000_000),len(t)-1)
    lo = np.maximum(hi-1,0)
    target = t+1_000_000_000
    j = np.where(abs(t[hi]-target)<abs(t[lo]-target),hi,lo)
    a = np.flatnonzero((j>np.arange(len(t)))&(abs(t[j]-target)<=60_000_000))
    b = j[a]
    # World-displacement position RPE avoids treating cross-run orientation as exact.
    dr = np.linalg.norm((p[b]-p[a])-(ref[b]-ref[a]),axis=1)
    dr_relative = np.linalg.norm(rot[a].inv().apply(p[b]-p[a])-ref_rot[a].inv().apply(ref[b]-ref[a]),axis=1)
    dang = ((ref_rot[a].inv()*ref_rot[b]).inv()*(rot[a].inv()*rot[b])).magnitude()*180/np.pi
    bad = np.flatnonzero(e>.50)
    split = np.flatnonzero((np.diff(bad)>1)|(np.diff(t[bad])>200_000_000))+1
    losses = [float((t[g[0]]-t[0])*1e-9) for g in np.split(bad,split)
              if len(g) and t[g[-1]]-t[g[0]]>=1_000_000_000]
    wall = 0.
    for part in re.search(r'Elapsed \(wall clock\) time \(h:mm:ss or m:ss\): (\S+)',timing)[1].split(':'):
        wall = wall*60+float(part)
    val = lambda key: np.array([float(row[key]) for row in x])
    runtime = val('total_s')*1000
    stage = np.array([float(row['load_ms']) for row in csv.DictReader((folder/'t11_paths.csv').open())])
    rms = lambda x: float(np.sqrt(np.mean(x*x)))
    assert all(0 <= int(row['updates']) <= 1 for row in x)
    rows.append(dict(dataset='Boreas',scope='short',method=arm,scans=len(t),reference_pairs=len(t),
        ATE_RMSE_m=rms(e),ATE_P95_m=np.percentile(e,95),max_m=e.max(),RPE_1s_m=rms(dr_relative),RPE_1s_deg=rms(dang),position_RPE_1s_m=rms(dr),
        severe_events=len(losses), first_severe_s=losses[0] if losses else '',
        map_updates=int(val('updates').sum()),mean_points=val('source').mean(),
        core_median_ms=np.median(runtime-stage),e2e_median_ms=np.median(runtime),e2e_P95_ms=np.percentile(runtime,95),
        e2e_max_ms=runtime.max(),offline_hz=len(t)/wall,
        peak_RSS_KiB=int(re.search(r'Maximum resident set size \(kbytes\): (\d+)',timing)[1])))
    with (out/f'Boreas_short_{arm}_trajectory.csv').open('w') as f:
        w = csv.writer(f,lineterminator="\n")
        w.writerow(['stamp_ns','x','y','z','ref_x','ref_y','ref_z','APE_m','map_updates'])
        w.writerows(zip(t,*p.T,*ref.T,e,val('updates').astype(int)))
prior = [r for r in csv.DictReader((out/'COMPARATIVE_RESULTS.csv').open()) if r['dataset']!='Boreas']
with (out/'COMPARATIVE_RESULTS.csv').open('w') as f:
    w = csv.DictWriter(f,fields,lineterminator="\n")
    w.writeheader()
    w.writerows(prior+rows)
