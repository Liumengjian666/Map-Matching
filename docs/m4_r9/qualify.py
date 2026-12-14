import hashlib,numpy as np,pandas as pd
from pathlib import Path
from subprocess import check_call
w=Path('../../run')
old=Path('/home/jian/m4_r8_ws/run')
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
rows=[]
for ds in ['Boreas','FusionPortable','east','west','turn']:
 for arm in ['H0','H1']:
  a,b,c=[p/ds/arm for p in [w/'legacy',w/'fixed',old/'fixed']]
  assert sha(a/'ids')==sha(b/'ids') and sha(c/'grid.csv')==sha(b/'grid.csv')
  f=pd.read_csv(b/'stats').iloc[0];h=pd.read_csv(c/'stats').iloc[0]
  assert np.array_equal(f.iloc[:14],h.iloc[:14])
  ids=np.fromfile(b/'ids',dtype=[('key','<i4',4),('n','<i4'),('mu','<f8',3)])
  assert len(ids)==f.parents+f.children and ids['n'].sum()==f.coarse_pts+f.fine_pts and ids['n'].min()>=6
  assert np.isfinite(ids['mu']).all()
  for path in [a,b]:
   m=np.loadtxt(path/'linear')
   assert np.isfinite(m).all() and np.allclose(m[:,:3].sum(1),1,atol=1e-10,rtol=0)
  diff=None
  if ds not in ('west','turn'):
   diff=np.max(abs(np.loadtxt(a/'fixed',delimiter=',',skiprows=1)[0]-np.loadtxt(c/'fixed',delimiter=',',skiprows=1)[0]))
   assert diff<1e-6
  rows.append([ds,arm+'c',len(ids),ids['n'].sum(),sha(a/'ids'),sha(b/'ids'),sha(c/'grid.csv'),diff])
pd.DataFrame(rows,columns='dataset arm leaves points legacy_sha256 new_sha256 R8_grid_sha256 replay_max'.split()).to_csv('TOPOLOGY.csv',index=False)
check_call(['python3','../m4_r8/gate.py'])
