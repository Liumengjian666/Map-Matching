import json,numpy as np,pandas as pd
from prepare_rt import root,pairs
from evaluate import losses
from scipy.spatial import cKDTree
out=[];ev=[]
for k in pairs:
 d=root/k;m=json.loads((d/'contract.json').read_text())
 print(k)
 with (d/'map.pcd').open('rb') as f:
  while not f.readline().startswith(b'DATA'):pass
  pts=np.fromfile(f,'<f4').reshape(-1,4)[:,:3]
 for arm in ['A','H0c','Geo','Shuffle']:
  f=pd.read_csv('archive/'+k+'_'+arm+'.csv.gz')
  t=f.stamp.to_numpy();s=f.elapsed_s
  if arm=='A':
   print('gaps',[(round((l-t[0])*1e-9,2),round((h-t[0])*1e-9,3)) for l,h in m['gaps']])
   p=np.loadtxt(root/m['query']/'lidar_poses.csv',delimiter=',',skiprows=1)[:,1:4]-m['origin']
   dist=cKDTree(pts).query(p)[0]
  if 'selected' in f:
   print(arm,f.qualified.sum(),f.different.sum(),f.selected.sum(),f.fine.sum(),f.fine.max())
  for a,b in losses(t,f.error_m.values):
   u=f[(t>=a)&(t<=b)]
   ev.append(dict(k=k,arm=arm,start=u.elapsed_s.min(),end=u.elapsed_s.max(),peak=u.error_m.max(),min_support=(u.hits/u.points).min(),gap_frames=u.imu_gap.sum(),fine_frames=(u.fine>0).sum(),peak_axis=u.along_m.abs().max(),max_origin_to_map=dist[u.index].max()))
  out.append(dict(k=k,arm=arm,points=f.points.mean(),hits=f.hits.mean(),raw_min=f.hits.min(),iters=f.iter.mean(),fine_hits=f.fine.sum(),selected=f.selected.sum() if 'selected' in f else 0,diff=f.different.sum() if 'different' in f else 0,qualified=f.qualified.sum() if 'qualified' in f else 0,map_to_sensor_max=dist.max(),median=np.median(dist)))
for name,data in [('SUPPORT',out),('INTERVALS',ev)]:
 df=pd.DataFrame(data);df.to_csv('archive/'+name+'.csv',index=False)
 print(df.round(3).to_string(index=False))
