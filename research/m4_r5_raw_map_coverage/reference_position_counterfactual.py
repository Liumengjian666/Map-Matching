#!/usr/bin/env python3
"""Offline coverage-only pose-position counterfactual; keeps causal attitude."""
import numpy as np, pandas as pd, json, time
from pathlib import Path
from scipy.spatial import cKDTree
root=Path('/home/jian/m4_r5_raw_map_ws'); run=root/'run'
n=56_862_207
xyz=np.memmap(run/'raw_map_world_xyz.f64',mode='r',dtype=np.float64,shape=(n,3))
sid=np.memmap(run/'raw_map_scan_id.i32',mode='r',dtype=np.int32,shape=(n,))
print('build tree',flush=True); t0=time.time(); tree=cKDTree(xyz,leafsize=32,compact_nodes=True,balanced_tree=True,copy_data=False); print('tree',time.time()-t0,flush=True)
p=pd.read_csv('/home/jian/m4_exclusive_ws/run/support/support_points.csv',float_precision='round_trip')
f=pd.read_csv('/home/jian/m4_exclusive_ws/run/support/F.csv',float_precision='round_trip').set_index('frame')
r=pd.read_csv('/home/jian/m4_exclusive_ws/run/support/reference.tsv',sep=r'\s+',header=None,names=['stamp_ns','rx','ry','rz'])
rows=[]
for frame in [75,2524,2548,2557,2580,2605]:
 g=p[p.frame==frame].copy(); z=f.loc[frame]
 delta_t=np.abs(r.stamp_ns.to_numpy(np.int64)-np.int64(z.stamp_ns)); j=int(delta_t.argmin()); ref=r.iloc[j]; dt=float(delta_t[j])*1e-6
 if dt>60.0:
  rows.append({'frame':frame,'reference_dt_ms':dt,'eligible_strict_reference':False,'note':'outside 60 ms strict association; not evaluated'}); continue
 delta=np.array([ref.rx-z.pred_x,ref.ry-z.pred_y,ref.rz-z.pred_z],dtype=np.float64)
 q=g[['x','y','z']].to_numpy(np.float64)+delta
 d,idx=tree.query(q,k=1,workers=-1)
 c10=tree.query_ball_point(q,r=.1,return_length=True,workers=-1)
 c30=tree.query_ball_point(q,r=.3,return_length=True,workers=-1)
 neither=g['class'].to_numpy()==0
 # Distinct mapping scans within .30m: bounded batches, scan IDs are original capture frame IDs.
 two=np.zeros(len(q),dtype=bool)
 for start in range(0,len(q),128):
  end=min(start+128,len(q)); lists=tree.query_ball_point(q[start:end],r=.3,workers=-1)
  for k, ids in enumerate(lists):
   if len(ids): two[start+k]=len(np.unique(np.asarray(sid[np.asarray(ids,dtype=np.int64)])))>=2
 rows.append({'frame':frame,'reference_dt_ms':dt,'eligible_strict_reference':True,'pred_to_ref_translation_m':float(np.linalg.norm(delta)),
  'original_neither':int(neither.sum()),'ref_pose_neither_raw_near_010m':int(((c10>0)&neither).sum()),'ref_pose_neither_raw_near_030m':int(((c30>0)&neither).sum()),'ref_pose_neither_two_scan_support_030m':int((two&neither).sum()),'all_source_raw_near_030m':int((c30>0).sum()),'all_source_raw_nearest_p50_m':float(np.median(d)),'all_source_raw_nearest_p95_m':float(np.quantile(d,.95))})
 print(rows[-1],flush=True)
pd.DataFrame(rows).to_csv(run/'REFERENCE_POSITION_COVERAGE_COUNTERFACTUAL.csv',index=False)
