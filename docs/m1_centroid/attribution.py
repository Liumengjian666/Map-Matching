"""Post-hoc additive error decomposition, no online changes."""
import numpy as np, pandas as pd
out=[]
for k in ['east','west']:
 base=pd.read_csv('../m7_radix/archive/'+k+'_Full.csv.gz')
 for a in ['P7','P19','P31']:
  f=pd.read_csv('archive/'+k+'_'+a+'.csv.gz')
  assert np.array_equal(base.stamp,f.stamp)
  for label,mask in [('all',f.frame>=0),('imu_gap',f.imu_gap),('outside_gap',~f.imu_gap),('old_A_event',f.elapsed_s.between(88.666,110.286) if k=='west' else f.frame<0)]:
   if not mask.any():continue
   x={q:float((f[q+'_m'][mask]**2-base[q+'_m'][mask]**2).sum()) for q in ['error','along','across','vertical']}
   out.append(dict(direction=k,arm=a,region=label,n=mask.sum(),**x,peak=f.error_m[mask].max(),min_hits=(f.hits[mask]/f.points[mask]).min()))
d=pd.DataFrame(out)
d.to_csv('SSE_DELTA.csv',index=False)
print(d.query("(direction=='east' & arm=='P19') | (direction=='west' & arm=='P7')").round(5).to_string(index=False))
