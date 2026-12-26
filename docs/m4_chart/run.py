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
 for key in ['OFF97','PLANE97']:env.pop(key,None)
 env.update(GATE89='1',GEOMETRY='Gate',CHART97=str(root/(k+'.cells')))
 if arm=='Plane':env['PLANE97']='1'
 if arm=='Off':env['OFF97']='1'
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
  v=pd.read_csv(out/'selection.csv')
  base=np.loadtxt(ref/'zero',delimiter=',')[ix,17:33]
  ix=v.replaced==0
  assert np.array_equal(mat[ix,5:],base[ix])
  assert np.all(v.end<=v.start+1e-8)
  if arm=='Off':assert ix.all()
  else:
   print('EXPOSURE',k,arm,v[['replaced','footprint','fine','checks']].values.tolist())
   assert v.replaced.sum()>0 and v.fine.sum()>0 and v.checks.sum()>0 and v.fd.max()<=1e-5
 else:
  f=pd.read_csv(out/'frames.csv')
  assert len(f)==n and np.isfinite(f.values).all()
  assert np.array_equal(f[['stamp','points']],hist[['stamp','points']].iloc[:n])
  assert (f.hits<=f.points).all() and f.valid.isin([0,1]).all()
  if arm!='Off':
   v=pd.read_csv(out/'selection.csv')
   assert len(v)==n and (f.fine[v.qualified==0]==0).all()
   assert (v.end<=v.start+1e-8).all()
   ix=v.replaced.cumsum()==0
   assert np.array_equal(f.loc[ix,['x','y','z']],hist.iloc[:n].loc[ix,['x','y','z']])
  if mode=='smoke':assert f.valid.all()
  else:
   assert (out/'zero').read_bytes().startswith((root/'smoke'/out.name/'zero').read_bytes())
 print('PASS',out,flush=True)
import sys
for mode in sys.argv[1:]:
 for arm in (['Off','Surface','Plane'] if mode=='fixed' else ['Surface','Plane']):
  for k in ['east','west']:run(mode,k,arm)
