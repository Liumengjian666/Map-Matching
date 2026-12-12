import pandas as pd,numpy as np
from pathlib import Path
w=Path('../../run')
f=pd.read_csv('FIXED_STATE_RESULTS.csv',float_precision='round_trip')
z=pd.read_csv('../m4_r7/SAME_STATE_FINE_TERMINALS.csv').rename(columns={'ds':'dataset'})
f=f.drop(columns=['stamp_ns','updates','total_ms','load_ms'],errors='ignore').merge(z[['dataset','frame','ns']],on=['dataset','frame'],validate='many_to_one')
assert len(f)==24
f.rename(columns={'ns':'stamp_ns'}).to_csv('FIXED_STATE_RESULTS.csv',index=False)
s=pd.read_csv('FRAMEWISE_SCALE_RESULTS.csv.gz')
rows=[]
for (ds,arm),a in s.groupby(['dataset','arm']):
 assert a.updates.sum()==len(a)
 assert a.frame.tolist()==list(range(len(a))) and a.stamp_ns.is_monotonic_increasing
 assert np.isfinite(a.filter(regex='^(ndt|pred|state)[0-3][0-3]$')).all().all()
 if ds=='Boreas':
  h=a[a.t>=908];assert len(h)==110
  rows.append([arm,len(h),np.sqrt(np.mean(h.ape**2)),h.ape.max(),h.hits.mean(),h.fine.mean(),h.updates.sum(),h.core_ms.median(),h.core_ms.quantile(.95)])
pd.DataFrame(rows,columns='arm frames ATE maximum hits fine updates median_ms p95_ms'.split()).to_csv('LATE.csv',index=False)
sm=[]
for p in sorted((w/'smoke').glob('*/*/layers.csv')):
 a=pd.read_csv(p);a['dataset']=p.parent.parent.name;a['arm']=p.parent.name;sm.append(a)
pd.concat(sm).to_csv('SMOKE.csv',index=False)
