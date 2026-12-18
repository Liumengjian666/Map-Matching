from pathlib import Path
import numpy as np,pandas as pd
z=pd.read_csv('TRAJECTORIES.csv.gz',float_precision='round_trip')
h=pd.read_csv('/home/jian/m4_corridor_ws/docs/m4_corridor/TRAJECTORIES.csv.gz',float_precision='round_trip')
cols='frame stamp window imu valid points hits fine iter px py pz mx my mz x y z qx qy qz qw'.split()
for a,b in [('G0','H0c'),('G1','H1c')]:
 x=z[(z.arm==a)&(z.shift_m==0)]
 y=h[(h.arm==b)&(h.shift_m==0)]
 assert len(x)==607 and np.array_equal(x[cols].values,y[cols].values)
print('zero observations and poses equal')
print(z.groupby(['arm','shift_m']).agg(n=('frame','size'),updates=('valid','sum'),seeds=('guided','sum'),points=('points','mean'),hits=('hits','mean'),probe=('probe_ms','median'),probe95=('probe_ms',lambda x:x.quantile(.95)),end95=('total_ms',lambda x:x.quantile(.95))).round(4))
d=pd.read_csv('EXPERIMENT_RESULTS.csv',index_col=[0,1])
for side in ['zero','both','both09']:
 for u,v in [('G0','H0c'),('G1','H1c'),('G1','G0'),('G1','H0c')]:
  r=d.loc[(u,side)]/d.loc[(v,side)]
  print(side,u,v,((r[['axial','ATE','core_ms','core_p95']]-1)*100).round(2).tolist())
print('maxRSS',pd.read_csv('RUNTIME_RESULTS.csv').RSS_KiB.max()/1024)
print(pd.read_csv('FIRST_FRAME.csv').query("arm=='G0'").groupby(['shift_m','dx','dy']).size())
