"""Post-hoc only. Evaluate each attempted transform on its originating scan, never revise emitted trajectory."""
from pathlib import Path
import numpy as np,pandas as pd
rows=[]
for k in ['east','west']:
 d=Path('archive/full')/k
 q=pd.read_csv('archive/'+k+'.csv.gz')
 f=pd.read_csv(d/'frames.csv.gz')
 u=pd.read_csv(d/'fixes.csv')
 ref=pd.read_csv('../hdl_rt/archive/'+k+'_H0c.csv.gz')
 assert np.array_equal(ref.stamp,f.mid)
 t=(f.mid-f.mid.iloc[0])*1e-9
 end=(f.end-f.mid.iloc[0])*1e-9
 p=np.column_stack([np.interp(end,t,ref['ref_'+c],right=np.nan) for c in 'xyz'])
 o=f[['o3','o7','o11']].values
 for j,b in u.iterrows():
  i=int(b.i)
  m=b[['m'+str(h) for h in range(16)]].values.reshape(4,4)
  pred=(m@np.r_[o[i],1])[:3]
  rows.append(dict(direction=k,i=i,s=end.iloc[i],accepted=int(b.accepted),fitness=b.fitness,trial_position_error=np.linalg.norm(pred-p[i]),emitted_position_error=q.end_error_m.iloc[i],local_displacement=np.linalg.norm(o[i]-o[2]),reference_displacement=np.linalg.norm(p[i]-p[2])))
x=pd.DataFrame(rows);x.to_csv('CORRECTION_AUDIT.csv',index=False)
for k,g in x.groupby('direction'):
 a=g[g.accepted==1];b=a[a.trial_position_error>.5]
 print(k,len(a),len(b));print(a.tail(3).round(4).to_string(index=False))
