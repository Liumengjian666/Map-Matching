from pathlib import Path
import os,subprocess,json
import numpy as np,pandas as pd
root=Path('../../run').resolve()
old=Path.home()/'m4_deskew_ws/run'
balance=Path.home()/'m7_radix_ws/run'
pairs=['east','west']
for k in pairs:
 for key in [k,json.loads((old/k/'contract.json').read_text())['query']]:
  if not (root/key).exists():(root/key).symlink_to(old/key)
  assert (root/key).resolve()==(old/key).resolve()
def run(mode,k,seed,arm):
 full=seed==0
 name=k+'_'+('Full' if full else arm+str(seed))
 d=root/k;out=root/mode/name;out.parent.mkdir(exist_ok=True)
 ts=np.loadtxt(d/'scans.tsv',dtype='int64',usecols=0)
 n=20 if mode=='smoke' else len(ts)
 ref=(old if full else balance)/('smoke' if mode=='smoke' else 'full')/(k+'_H0c' if full else k+'_H'+str(seed))
 cfg=old/('smoke' if mode=='smoke' else 'full')/(k+'-input')
 env=dict(os.environ,LC_ALL='C',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',LD_LIBRARY_PATH='/opt/ros/noetic/lib',LD_PRELOAD='/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0',POINT_SEED=str(seed))
 for key in ['R9_AUDIT','R9_LEGACY','R9_SEED_ONLY','GEOMETRY','REPLAY85']:env.pop(key,None)
 if not full:env['GEOMETRY']='Shuffle' if arm=='S' else 'Held'
 if mode=='fixed':env['REPLAY85']=str(ref/'zero')
 exe=(old if full else root)/'build/causal'
 if not out.exists():
  print('START',out,flush=True)
  with out.with_suffix('.log').open('xb') as log:
   subprocess.run(['/usr/bin/time','-v','-o',out.with_suffix('.time'),exe,d,d/'map.pcd','H0c' if full else 'H1c','0',out],env=env,cwd=cfg,stdout=log,stderr=subprocess.STDOUT,check=True)
 assert 'Exit status: 0' in out.with_suffix('.time').read_text()
 a=pd.read_csv(out/'frames.csv',skiprows=1,names='window frame stamp imu points valid iter hits fine'.split()+list(range(32))) if mode=='fixed' else pd.read_csv(out/'frames.csv');hist=pd.read_csv(ref/'frames.csv')
 b=pd.read_csv(out/'desk.csv')
 ii=[0,n//2,n-1] if mode=='fixed' else np.arange(n)
 assert np.array_equal(a.frame,ii) and np.array_equal(b.timestamp,ts[ii])
 assert (out/'states').read_bytes()==(ref/'states').read_bytes()
 if full:
  assert (out/'zero').read_bytes()==(ref/'zero').read_bytes()
 else:
  pick=pd.read_csv(ref/'desk.csv').iloc[ii]
  assert np.array_equal(b.id_hash,pick.id_hash) and np.array_equal(b.source,pick.source)
  assert np.array_equal(a.points,hist.iloc[ii].points) and (a.points==b.source//2).all()
  assert (b.compensated<=b.raw_count).all() and (b.compensated>=a.points).all()
  if mode!='full':
   assert (b.max_xyz<=1e-4).all() and b.group_ok.all()
  votes=pd.read_csv(out/'selection.csv')
  assert len(votes)==len(a) and (votes.probe_n==np.minimum(1024,b.source-a.points)).all()
  assert (votes.selected<=votes.eligible).all() and (votes.selected<=votes.qualified*votes.common).all()
  assert (a.fine[votes.selected==0]==0).all()
  if mode=='fixed' and arm=='S':
   other=pd.read_csv(out.with_name(k+'_D7')/'selection.csv')
   assert votes.drop(columns=['selection_ms','probe_ms']).equals(other.drop(columns=['selection_ms','probe_ms']))
  if mode!='fixed':
   prefix=votes.selected.cumsum()==0
   cols='hits iter valid x y z qx qy qz qw'.split()
   assert np.array_equal(a.loc[prefix,cols].values,hist.loc[prefix,cols].values)
 if mode!='fixed':
  assert np.isfinite(a.values).all() and (a.hits<=a.points).all() and (a.valid<=1).all()
  if mode=='smoke':assert a.valid.all()
  if mode=='full' and seed==7:
   pre=pd.read_csv(root/'smoke'/name/'frames.csv')
   cols='hits iter valid x y z qx qy qz qw'.split()
   assert np.array_equal(a.iloc[:20][cols].values,pre[cols].values)
 print('PASS',mode,name,len(a),flush=True)
for mode in ['fixed','smoke','full']:
 for seed in ([0,7,19,31] if mode=='full' else [7]):
  for arm in (['D','S'] if seed else ['Full']):
   for k in pairs:run(mode,k,seed,arm)
