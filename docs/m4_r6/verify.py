"""Validate all archived trajectories without running the estimator."""
from pathlib import Path
import pandas as pd,numpy as np,json
base=Path(__file__).resolve().parent
def csv(key): return pd.read_csv(base/key)
f=csv('FRAMEWISE_SCALE_RESULTS.csv.gz')
s=csv('FULL_LOCALIZATION_RESULTS.csv')
assert len(s)==24 and len(f)==64716
for ds,x in f.groupby('dataset'):
 a=x[x.arm=='A']
 assert len(x)==4*len(a)
 for arm in 'ABCD':
  y=x[x.arm==arm]
  assert np.array_equal(a.stamp_ns,y.stamp_ns) and y.stamp_ns.is_monotonic_increasing and y.stamp_ns.is_unique
  assert y.updates.isin([0,1]).all() and np.array_equal(y.updates,y.decision!='REJECT')
  assert np.array_equal(y.ape.isna(),a.ape.isna())
  row=s[(s.arm==arm)&(s.dataset==ds)].iloc[0]
  assert len(y)==row.frames and y.ape.count()==row.pairs
  assert np.allclose([np.sqrt((y.ape**2).mean()),np.sqrt((y.rpe**2).mean()),y.core_ms.median(),y.core_ms.quantile(.95)],[row.ATE,row.RPE,row.core_ms,row.p95_ms])
  if arm=='D':
   n=np.minimum(y.input,1024)
   assert np.array_equal(y.i05>=0,(2*y.probe1<n)&(2*y.probe05>n)&(y.probe05>=250)&(y.coarse_valid==1))
 print(ds,len(a),a.coarse_valid.sum())
print(f.query("dataset=='Boreas' and arm=='B' and frame in [3480,4600,4696]")[['frame','t','ape','n05']])
result=dict(task='M4-R6',frames=len(f),runs=len(s),protocol='PREREGISTRATION.md',D='FAIL',ROS1='NOT_RUN',Orin='NOT_RUN',D_evidence='OMNI pooled C accuracy gain. Probe heuristic not independently validated before D.',units=dict(distance='m',duration='s',core_ms='median ms'),limitations=['Conditional initial states','Boreas B divergence','No pooled ranking across datasets'])
for name in ['FULL_LOCALIZATION_RESULTS','OMNI','events','late']:
 result[name]=json.loads(csv(name+'.csv').to_json(orient='records',double_precision=15))
(base/'results.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
