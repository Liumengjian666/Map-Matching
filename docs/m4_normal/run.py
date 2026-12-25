from pathlib import Path
import os,subprocess,json
import numpy as np,pandas as pd
root=Path('../../run').resolve()
old=Path.home()/'m4_deskew_ws/run'
for k in ['east','west']:
 for key in [k,json.loads((old/k/'contract.json').read_text())['query']]:
  if not (root/key).exists():(root/key).symlink_to(old/key)
  assert (root/key).resolve()==(old/key).resolve()
def run(mode,k,arm):
 d=root/k;out=root/mode/(k+'_'+arm);out.parent.mkdir(exist_ok=True)
 cfg=old/('smoke' if mode=='smoke' else 'full')/(k+'-input')
 ref=old/'full'/(k+'_H0c')
 env=dict(os.environ,LC_ALL='C',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',LD_LIBRARY_PATH='/opt/ros/noetic/lib',LD_PRELOAD='/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0')
 for key in ['R9_AUDIT','R9_LEGACY','R9_SEED_ONLY','GEOMETRY','REPLAY85','LINEAR88','GATE89']:env.pop(key,None)
 env.pop('PROJECT96',None)
 if arm=='Flat':env['PROJECT96']='1'
 if arm in ['Gate','Flat']:env.update(GATE89='1',GEOMETRY='Gate')
 if mode=='fixed':env['REPLAY85']=str(ref/'zero')
 if not out.exists():
  print('START',out,flush=True)
  with out.with_suffix('.log').open('xb') as log:
   subprocess.run(['/usr/bin/time','-v','-o',out.with_suffix('.time'),root/'build/causal',d,d/'map.pcd','H0c','0',out],env=env,cwd=cfg,stdout=log,stderr=subprocess.STDOUT,check=True)
 assert 'Exit status: 0' in out.with_suffix('.time').read_text()
 hist=pd.read_csv(ref/'frames.csv')
 n=20 if mode=='smoke' else len(hist)
 assert (out/'states').read_bytes()==(ref/'states').read_bytes()
 if mode=='fixed':
  mat=np.loadtxt(out/'frames.csv',delimiter=',',skiprows=1)
  ix=[0,n//2,n-1]
  assert np.array_equal(mat[:,0],ix) and np.array_equal(mat[:,2],hist.points.iloc[ix])
  assert np.isfinite(mat).all() and (mat[:,4]>=250).all()
  q=pd.read_csv(out/'selection.csv')
  assert q.qualified.sum()>0 and q.qualified.sum()<3
  past=Path.home()/'m4_open_ws/run/fixed'/(k+'_Gate')
  assert np.array_equal(q.qualified,pd.read_csv(past/'selection.csv').qualified)
  base=np.loadtxt(past/'frames.csv',delimiter=',',skiprows=1)
  assert np.array_equal(mat[q.qualified==0],base[q.qualified==0])
  if arm=='Gate':assert np.array_equal(mat,base)
  else:assert len(np.loadtxt(out/'cert'))==6
 else:
  f=pd.read_csv(out/'frames.csv')
  assert len(f)==n and np.isfinite(f.values).all()
  assert np.array_equal(f[['stamp','points']],hist[['stamp','points']].iloc[:n])
  assert (f.hits<=f.points).all() and f.valid.isin([0,1]).all()
  if arm=='Flat':
   v=pd.read_csv(out/'selection.csv')
   assert len(v)==n and (f.fine[v.qualified==0]==0).all()
   ix=v.qualified.cumsum()==0
   assert np.array_equal(f.loc[ix,['x','y','z']],hist.iloc[:n].loc[ix,['x','y','z']])
  if mode=='smoke':assert f.valid.all()
  else:
   assert (out/'zero').read_bytes().startswith((root/'smoke'/out.name/'zero').read_bytes())
 import hashlib
 receipt=pd.read_csv('../m4_open/MAP.csv')
 assert hashlib.sha256((out/'grid.csv').read_bytes()).hexdigest()==receipt.loc[(receipt.direction==k)&(receipt.arm=='Gate'),'grid_sha256'].iloc[0]
 print('PASS',out,flush=True)
import sys
for mode in sys.argv[1:]:
 assert mode in ['fixed','smoke','full']
 for arm in (['Gate','Flat'] if mode=='fixed' else ['Flat']):
  for k in ['east','west']:run(mode,k,arm)
