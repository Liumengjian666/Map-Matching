"""Evaluate fixed-map trajectories with the DIFF-derived transform and no fitting."""
import csv
from pathlib import Path
import re
import sys

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

root = Path(sys.argv[1])
r = np.load(root / 'iilabs_v2/offline_reference.npz')
records = []
output = Path(sys.argv[2])
output.mkdir(exist_ok=True)
for directory in sorted((root/'baselines').iterdir()):
    logfile = directory / 'trajectory.csv'
    if not logfile.is_file():
        continue
    clock = Path(str(directory)+'.time.txt').read_text()
    if 'Exit status: 0' not in clock:
        continue
    scope, method = directory.name.split('_',1)
    rows = list(csv.DictReader(logfile.open()))
    expected = np.loadtxt(root/'iilabs_v2'/scope/'scans.tsv', dtype=np.int64, usecols=0)
    t = np.array([int(x['stamp_ns']) for x in rows], dtype=np.int64)
    np.testing.assert_array_equal(t, expected)
    stamps = r['stamps']
    ix = np.searchsorted(stamps, t)
    assert ((ix>0)&(ix<len(stamps))).all()
    assert (stamps[ix]-stamps[ix-1] <= 20_000_000).all()
    t0 = stamps[0]
    ts = (stamps-t0)*1e-9
    tt = (t-t0)*1e-9
    truth = np.repeat(np.eye(4)[None], len(t), axis=0)
    truth[:,:3,3] = np.array([np.interp(tt, ts, c) for c in r['p'].T]).T
    truth[:,:3,:3] = Slerp(ts, Rotation.from_quat(r['q']))(tt).as_matrix()
    truth = r['map_world'] @ truth @ r['base_lidar']
    mats = lambda name: np.array([[float(x[f'{name}{j}{k}']) for j in range(4) for k in range(4)] for x in rows]).reshape(-1,4,4)
    estimate = mats('state')
    errors = np.linalg.norm(estimate[:,:3,3]-truth[:,:3,3],axis=1)
    hi = np.minimum(np.searchsorted(t,t+1_000_000_000),len(t)-1)
    lo = np.maximum(0,hi-1)
    target = t+1_000_000_000
    b = np.where(abs(t[hi]-target)<abs(t[lo]-target),hi,lo)
    a = np.flatnonzero((b>np.arange(len(t)))&(abs(t[b]-target)<=60_000_000))
    b = b[a]
    gt_motion = np.linalg.inv(truth[a]) @ truth[b]
    est_motion = np.linalg.inv(estimate[a]) @ estimate[b]
    motion_error = np.linalg.inv(gt_motion) @ est_motion
    rms = lambda x: float(np.sqrt(np.mean(np.square(x))))
    # Existing M8 severe loss: >0.50 m for >=1 s, split at >200 ms gaps.
    bad = np.flatnonzero(errors>.50)
    split = np.flatnonzero((np.diff(bad)>1) | (np.diff(t[bad])>200_000_000))+1
    losses = [(float((t[g[0]]-t[0])*1e-9),float((t[g[-1]]-t[0])*1e-9))
              for g in np.split(bad,split) if len(g) and t[g[-1]]-t[g[0]]>=1_000_000_000]
    wall = 0.
    for piece in re.search(r'Elapsed \(wall clock\) time \(h:mm:ss or m:ss\): (\S+)',clock)[1].split(':'):
        wall = 60*wall + float(piece)
    v = lambda key: np.asarray([float(x[key]) for x in rows])
    load = np.array([float(x['load_ms']) for x in csv.DictReader((directory/'t11_paths.csv').open())])
    frame_ms = v('total_s')*1000
    sampler = directory/'sampling_timing.csv'
    points = v('source')
    selection_ms = None
    if sampler.is_file():
        sample_rows = list(csv.DictReader(sampler.open()))
        points = np.array([int(x['actual_ndt_input']) for x in sample_rows])
        selection_ms = round(float(np.median([float(x['selection_ms']) for x in sample_rows])),6)
    assert all(0 <= int(x['updates']) <= 1 for x in rows)
    records.append(dict(dataset='IILABS',scope=scope,method=method,scans=len(t),reference_pairs=len(t),
        ATE_RMSE_m=rms(errors),ATE_P95_m=float(np.percentile(errors,95)),max_m=float(errors.max()),
        RPE_1s_m=rms(np.linalg.norm(motion_error[:,:3,3],axis=1)),
        RPE_1s_deg=rms(Rotation.from_matrix(motion_error[:,:3,:3]).magnitude()*180/np.pi),
        position_RPE_1s_m=rms(np.linalg.norm(
            (estimate[b,:3,3]-estimate[a,:3,3])-(truth[b,:3,3]-truth[a,:3,3]),axis=1)),
        severe_events=len(losses),first_severe_s=losses[0][0] if losses else '',
        map_updates=int(v('updates').sum()),mean_points=float(points.mean()),selection_median_ms=selection_ms,
        core_median_ms=float(np.median(frame_ms-load)),e2e_median_ms=float(np.median(frame_ms)),
        e2e_P95_ms=float(np.percentile(frame_ms,95)),e2e_max_ms=float(frame_ms.max()),
        offline_hz=len(t)/wall,peak_RSS_KiB=int(re.search(r'Maximum resident set size \(kbytes\): (\d+)',clock)[1])))
    with (output/f'{scope}_{method}_trajectory.csv').open('w') as f:
        w=csv.writer(f,lineterminator="\n")
        w.writerow(['stamp_ns','x','y','z','ref_x','ref_y','ref_z','APE_m','map_updates'])
        w.writerows(zip(t,*estimate[:,:3,3].T,*truth[:,:3,3].T,errors,v('updates').astype(int)))
if records:
    with (output/'COMPARATIVE_RESULTS.csv').open('w') as f:
        w=csv.DictWriter(f,list(records[0]),lineterminator="\n")
        w.writeheader()
        w.writerows(records)
