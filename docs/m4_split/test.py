import numpy as np, pandas as pd,sys
from pathlib import Path
from scipy.spatial.transform import Rotation
def jac():
 rng=np.random.default_rng(7)
 errs=[]
 for _ in range(30):
  R=Rotation.random(random_state=rng).as_matrix()
  n,p,d,t,t0,mu=rng.normal(size=(6,3))
  d/=np.linalg.norm(d)
  P=np.eye(3)-np.outer(d,d)
  J=np.r_[np.cross(p,R.T@n),n@P@R]
  def f(x):return n@(R@Rotation.from_rotvec(x[:3]).apply(p)+t0+P@(t+R@x[3:]-t0)-mu)
  h=1e-6
  errs.append(max(abs(J-np.array([(f(x)-f(-x))/(2*h) for x in h*np.eye(6)]))))
  assert abs(J[3:]@R.T@d)<1e-12
 print('max abs error',max(errs));assert max(errs)<1e-8
def joint(p):
 return pd.read_csv(p/'joint.csv',names='stamp_ns frame mode fine coarse tries accepted rejected submit iterations hash x y z initial Hnorm'.split())
if __name__=='__main__':
 phase=sys.argv[1]
 jac()
 if phase=='math':sys.exit()
 p=Path('run')/phase/'shield'/('X' if phase=='fixed' else 'C')
 a=pd.read_csv(p/'F.csv')
 b=joint(p)
 print(b.to_string(index=False)[:2300])
 assert np.isfinite(b[['x','y','z','Hnorm']]).all().all() and (b.tries==b.accepted+b.rejected).all()
 assert a.corrections.isin([0,1]).all()
 if phase=='fixed':
  ref=pd.read_csv('run/gate/F.csv')
  for col in ['stamp_ns','selected_xyz_hash','x','y','z']:assert (a[col]==ref[col]).all()
  assert b.groupby('mode').frame.apply(list).to_dict()==dict(B=[40,80,119,159,199],C=[40,80,119,159,199])
  h=pd.read_csv('run/gate/shield.linearizations.csv').query('iter==0').set_index('frame')
  for r in b.itertuples():
   assert r.hash==int(a.selected_xyz_hash[r.frame]) and r.initial==h.effective[r.frame]
   mat=np.array([[h.loc[r.frame,'H%d%d'%(min(i,j),max(i,j))] for i in range(6)] for j in range(6)])
   assert np.isclose(np.linalg.norm(mat),r.Hnorm,rtol=1e-9)
 else:
  assert len(a)==20 and np.isfinite(a[['x','y','z']]).all().all()
  assert (a.corrections.values[b.frame]==b.submit.values).all()
 assert b.submit.any()
 Path('run/'+phase+'.pass').touch()
