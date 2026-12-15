import os,sys,json,subprocess
from pathlib import Path
import numpy as np,pandas as pd
from prepare_rt import root,pairs
exe=Path.home()/'m4_geo_ws/run/build/causal'
def run(mode,k,arm):
 d=root/k; out=root/mode/(k+'_'+arm)
 meta=json.loads((d/'contract.json').read_text())
 ts=np.loadtxt(d/'scans.tsv',usecols=0,dtype='int64')
 n=20 if mode=='smoke' else meta['n']
 cfg=out.parent/(k+'-input');cfg.mkdir(parents=True,exist_ok=True)
 (cfg/'WINDOWS.csv').write_text(f'window,start,stop,stamp,count,dx,dy\n0,0,{n},{ts[0]},{n},0,0\n')
 env=dict(os.environ,LC_ALL='C',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',LD_LIBRARY_PATH='/opt/ros/noetic/lib',LD_PRELOAD='/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0')
 for key in ['R9_AUDIT','R9_LEGACY','R9_SEED_ONLY','GEOMETRY']:env.pop(key,None)
 alg=arm
 if arm in ['Geo','Shuffle']:env['GEOMETRY']=arm;alg='H1c'
 if not out.exists():
  print('START',out,flush=True)
  with out.with_suffix('.log').open('xb') as log:
   subprocess.run(['/usr/bin/time','-v','-o',out.with_suffix('.time'),exe,d,d/'map.pcd',alg,'0',out],cwd=cfg,env=env,stdout=log,stderr=subprocess.STDOUT,check=True)
 assert 'Exit status: 0' in out.with_suffix('.time').read_text()
 x=pd.read_csv(out/'frames.csv')
 assert len(x)==n and np.array_equal(x.stamp,ts[:n]) and np.array_equal(x.imu,x.stamp)
 assert np.isfinite(x.values).all() and x.valid.isin([0,1]).all() and ((x.hits>=250)|(x.valid==0)).all()
 assert np.max(abs(np.linalg.norm(x[['qx','qy','qz','qw']],axis=1)-1))<.001
 if mode=='smoke':assert x.hits.iloc[0]>=250 and x.valid.sum()>0
 a=out.parent/(k+'_A')
 assert (out/'states').read_bytes()==(a/'states').read_bytes()
 b=pd.read_csv(a/'frames.csv')
 assert np.array_equal(x.points,b.points) and np.array_equal(x.iloc[0][['px','py','pz']],b.iloc[0][['px','py','pz']])
 if arm in ['Geo','Shuffle']:
  y=pd.read_csv(out/'selection.csv')
  assert len(y)==n and not ((y.qualified==0)&(y.selected>0)).any() and not ((y.selected==0)&(x.fine>0)).any()
  h=pd.read_csv(out.parent/(k+'_H0c')/'frames.csv')
  idx=y.selected.cumsum()==0
  cols='px py pz mx my mz x y z qx qy qz qw valid hits'.split()
  assert np.array_equal(x.loc[idx,cols].values,h.loc[idx,cols].values)
 if mode=='full':
  s=pd.read_csv(root/'smoke'/out.name/'frames.csv')
  cols='frame stamp points valid hits px py pz mx my mz x y z qx qy qz qw'.split()
  assert np.array_equal(x[cols].iloc[:20].values,s[cols].values)
 print('VERIFIED',out,len(x),x.valid.sum(),x.hits.min(),flush=True)
if __name__=='__main__':
 arms=['Shuffle'] if 'shuffle' in sys.argv else ['A','H0c','Geo']
 for mode in ['smoke','full']:
  for arm in arms:
   for k in pairs:run(mode,k,arm)
