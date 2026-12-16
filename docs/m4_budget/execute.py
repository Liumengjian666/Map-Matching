import sys,os,subprocess
from pathlib import Path
import numpy as np,pandas as pd
sys.path.insert(0,str(Path('../m4_rt').resolve()))
from prepare_rt import root,pairs
old=Path.home()/'m4_deskew_ws/run'
def run(mode,k,kind,seed):
 arm=kind+str(seed);d=root/k;dst=root/mode/(k+'_'+arm)
 ts=np.loadtxt(d/'scans.tsv',dtype='int64',usecols=0)
 n=20 if mode=='smoke' else len(ts)
 cfg=root/mode/(k+'-input');cfg.mkdir(parents=True,exist_ok=True)
 (cfg/'WINDOWS.csv').write_text(f'window,start,stop,stamp,count,dx,dy\n0,0,{n},{ts[0]},{n},0,0\n')
 env=dict(os.environ,LC_ALL='C',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',LD_LIBRARY_PATH='/opt/ros/noetic/lib',LD_PRELOAD='/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0',POINT_SEED=str(seed),PRIORITY='yes' if kind in 'PS' else 'no')
 for key in ['R9_AUDIT','R9_LEGACY','R9_SEED_ONLY','GEOMETRY']:env.pop(key,None)
 if kind!='H':env['GEOMETRY']='Shuffle' if kind=='S' else 'Geo'
 if not dst.exists():
  print('START',dst,flush=True)
  with dst.with_suffix('.log').open('xb') as log:
   subprocess.run(['/usr/bin/time','-v','-o',dst.with_suffix('.time'),root/'build/causal',d,d/'map.pcd','H0c' if kind=='H' else 'H1c','0',dst],cwd=cfg,env=env,stdout=log,stderr=subprocess.STDOUT,check=True)
 assert 'Exit status: 0' in dst.with_suffix('.time').read_text()
 x=pd.read_csv(dst/'frames.csv');b=pd.read_csv(dst/'budget.csv')
 h=old/mode/(k+'_H0c')
 assert (h/'states').read_bytes()==(dst/'states').read_bytes()
 assert len(x)==len(b)==n and np.array_equal(x.stamp,ts[:n]) and np.array_equal(x.stamp,x.imu)
 assert np.isfinite(x.values).all() and np.isfinite(b.values).all() and (x.valid.isin([0,1])).all()
 assert np.array_equal(x.points,pd.read_csv(h/'frames.csv').points) and np.array_equal(x.points,b.source)
 assert np.array_equal(b.index64,np.arange(n)) and (b.used==x.points//2).all()
 assert (x.fine<=x.hits).all() and (x.hits<=b.used).all() and ((x.valid==0)|(x.hits>=250)).all()
 assert np.max(abs(np.linalg.norm(x[['qx','qy','qz','qw']],axis=1)-1))<.001
 if kind in 'PS':assert (b.kept==np.minimum(b.used,b.region)).all()
 if kind!='H':
  s=pd.read_csv(dst/'selection.csv');assert len(s)==n and ((s.qualified>0)|(s.selected==0)).all()
  assert ((s.selected>0)==(b.region>0)).all() and ((b.region>0)|(x.fine==0)).all()
 u=pd.read_csv(dst.parent/(k+'_H'+str(seed))/'budget.csv')
 assert ((b.added>0)==(b.id_hash!=u.id_hash)).all()
 if kind in 'GH':assert not b.added.any()
 cols='px py pz mx my mz x y z qx qy qz qw valid hits'.split()
 if kind=='P':
  g=dst.parent/(k+'_G'+str(seed));v=pd.read_csv(g/'frames.csv')
  ix=b.added.cumsum()==0
  assert np.array_equal(x.loc[ix,cols].values,v.loc[ix,cols].values)
  first=int(ix.sum())
  if first<n:
   assert np.array_equal(x.loc[first,cols[:3]],v.loc[first,cols[:3]])
   # OpenMP reduction of diagnostic delta_mean has non-deterministic last bits.
   lhs,rhs=[pd.read_csv(path/'desk.csv',float_precision='round_trip').iloc[[first]] for path in (dst,g)]
   fields=[c for c in lhs if c not in ('delta_mean','front_ms')]
   assert lhs[fields].equals(rhs[fields])
   assert abs(lhs.delta_mean.item()-rhs.delta_mean.item())<=8*np.finfo(float).eps*lhs.delta_mean.item()
 if mode=='smoke':assert x.hits.iloc[0]>=250 and x.valid.sum()>0
 else:
  pre=root/'smoke'/dst.name
  assert np.array_equal(x[cols].iloc[:20].values,pd.read_csv(pre/'frames.csv')[cols].values)
  assert np.array_equal(b.id_hash.iloc[:20],pd.read_csv(pre/'budget.csv').id_hash)
 print('VERIFIED',dst,len(x),x.valid.sum(),sum((b.added>0)&(x.fine>0)),flush=True)
for mode in ['smoke','full']:
 for seed in [7,19,31]:
  for kind in 'HGSP':
   for k in pairs:run(mode,k,kind,seed)
