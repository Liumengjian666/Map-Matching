import pandas as pd,numpy as np, json
from pathlib import Path
r=Path('../../run')
rows=[]
for k in ['east','west']:
 m=json.loads((r/k/'contract.json').read_text())
 p=pd.read_csv(r/m['query']/'lidar_poses.csv')[['easting','northing','altitude']].values-m['origin']
 f=pd.read_csv('archive/'+k+'_F.csv.gz')
 b=pd.read_csv('archive/'+k+'_Off.csv.gz')
 for name,cols in [('pred','px py pz'),('match','mx my mz')]:f[name]=np.linalg.norm(f[cols.split()].values-p,axis=1)
 f['off']=b.error_m
 s=f.index[f.event][0];j=f.index[f.valid==0][0]
 print(k,'imu_gap',f.elapsed_s[f.imu_gap].values,'first severe, first reject',s,j,'event updates',f.loc[f.event,'valid'].sum())
 for label,a in [('start',0),('pre',s-1),('event',s),('reject',j),('end',len(f)-1)]:
  rows.append(dict(direction=k,stage=label,**f.loc[a,'frame elapsed_s pred match error_m off along_m across_m vertical_m hits chosen tangent valid imu_gap attitude_deg'.split()].to_dict()))
 print('first 20 F/Off RMSE',*[np.mean(x.error_m[:20]**2)**.5 for x in [f,b]])
 print('event-free core',f[~f.event].core_ms.median(),'rejected',f[f.valid==0].core_ms.median())
df=pd.DataFrame(rows);df.to_csv('ONSETS.csv',index=False);print(df.round(4).to_string(index=False))
