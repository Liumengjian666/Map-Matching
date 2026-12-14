import pandas as pd,numpy as np,sys,json
from pathlib import Path
run=Path('../../run')
mode=sys.argv[1]
w=pd.read_csv('WINDOWS.csv')
s=np.concatenate([np.arange(a.start,a.stop) for a in w.itertuples()])
h=pd.read_csv(Path.home()/'m4_r9_ws/run/full/FusionPortable/H0/trajectory.csv',float_precision='round_trip').iloc[s]
q=np.loadtxt(run/'H0c_0/zero',delimiter=',')
assert np.array_equal(q[:,0],s)
delta=abs(q[:,1:]-h[[k+str(i)+str(j) for k in ['pred','ndt','state'] for i in range(4) for j in range(4)]].values)
print('max prediction, match and state difference',delta.reshape(-1,3,16).max(axis=(0,2)))
assert delta.max()<=1e-5
states=(run/'H0c_0/states').read_text().splitlines()
checks=[]
for sign in ([0] if mode=='zero' else [0,1,-1]):
 for arm in ['H0c','H1c','A']:
  p=run/f'{arm}_{sign}'
  assert 'Exit status: 0' in Path(str(p)+'.time').read_text()
  f=pd.read_csv(p/'frames.csv')
  assert np.array_equal(f.frame,s) and np.array_equal(f.stamp,h.stamp_ns)
  assert np.array_equal(f.imu,h.latest_imu_ns) and np.array_equal(f.points,h.source)
  assert f.valid.isin([0,1]).all() and np.isfinite(f.to_numpy()).all()
  if not sign and arm=='H0c': assert np.array_equal(f.valid,h.updates)
  a=(p/'states').read_text().splitlines()
  assert len(a)==len(states)==12
  for i,(u,v) in enumerate(zip(states,a)):
   assert len(u.split())==280 and u.split()[:-3]==v.split()[:-3]
   assert int(v.split()[1])==int(w.stamp.iloc[i])
   start=np.array(v.split()[-3:],float)
   diff=start-np.array(u.split()[-3:],float)
   assert np.linalg.norm(diff-sign*np.array([w.dx[i],w.dy[i],0]))<1e-5
   assert np.array_equal(start.astype('f'),f[f.window==i].iloc[0][['px','py','pz']].values.astype('f'))
  load,prefix,err=np.loadtxt(p/'receipt')
  checks.append([arm,sign,len(f),f.valid.sum(),load,prefix,err])
print(checks)
pd.DataFrame(checks,columns='arm shift scans updates map_s prefix_s max_prefix_error'.split()).to_csv('CHECKS.csv',index=False)
if mode=='zero':(run/'verified').touch()
