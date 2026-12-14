import numpy as np,pandas as pd,sys
from pathlib import Path
phase=sys.argv[1]
assert phase in ['math','fixed','smoke']
if phase=='math':
 R=np.array([[0.,1,0],[-1,0,0],[0,0,1]])
 d=np.array([.6,.8,0])
 s=.05
 def h(x):return .01*x[0]-.02*x[1]
 def g(d):return -np.dot([.01,-.02,0],R@d)/s
 e=1e-6
 assert abs((h(-e*R@d/s)-h(e*R@d/s))/(2*e)-g(d))<1e-9
 assert g(d)**2==g(-d)**2
 print('analytic affine pixel derivative and axis sign OK')
 sys.exit()
base=Path('run')/phase/'shield'/('X' if phase=='fixed' else 'C')
f=pd.read_csv(base/'F.csv')
hist=pd.read_csv('/home/jian/m2_native_ws/run/1/on/shield/F.csv',nrows=len(f))
assert np.array_equal(f.stamp_ns,hist.stamp_ns) and f.corrections.isin([0,1]).all()
z=pd.read_csv(base/'changes.csv',names='frame mode pool coarse queries eligible n pre post'.split())
assert (z.n<=z.eligible).all() and (z.loc[z['mode']=='C','post']>=z.loc[z['mode']=='C','pre']).all()
if phase=='fixed':
 assert len(f)==200 and np.array_equal(f[['x','y','z','selected_xyz_hash']],hist[['x','y','z','selected_xyz_hash']])
 p=pd.read_csv(base/'fixed.csv',names='frame stamp mode n hits x y z'.split())
 assert len(p)==18 and p.groupby('frame').n.nunique().max()==1 and (p.hits>0).all()
 assert z.groupby('frame').n.nunique().max()==1
 ids=pd.read_csv(base/'ids.csv',names='frame mode old new a b'.split())
 for _,g in ids.groupby(['frame','mode']):
  assert len(set(g.old)|set(g.new))==2*len(g)
 print(p.to_string(index=False))
else:
 assert len(f)==20 and np.isfinite(f[['x','y','z']]).all().all()
 print('smoke',len(f),sum(f.corrections))
print(z.to_string(index=False)[:640])
Path('run/'+phase+'.pass').touch()
