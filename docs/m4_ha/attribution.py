"""Post hoc descriptive partition only, never changes preregistered tests."""
import pandas as pd
rows=[]
for k in ['east','west']:
 x=pd.read_csv('archive/'+k+'_Direction.csv.gz')
 a=pd.read_csv('../m3_hv/archive/'+k+'_Plane.csv.gz')
 b=pd.read_csv('../m3_tangent_rt/archive/'+k+'_Off.csv.gz')
 assert x.stamp.equals(a.stamp) and x.stamp.equals(b.stamp)
 for name,w in [('all',x.frame>=0),('on',x.budget>0),('no',x.budget==0),('prefix',x.frame<x[x.budget>0].frame.min())]:
  rows.append([k,name,int(w.sum()),*((z.along_m[w]**2).sum() for z in [a,b,x])])
pd.DataFrame(rows,columns='scene partition frames Plane_sse Off_sse Direction_sse'.split()).to_csv('PARTITION.csv',index=False)
