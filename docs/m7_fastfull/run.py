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
def run(mode,k,seed):
 full=seed==0
 name=k+'_'+'Fast'
 d=root/k;out=root/mode/name;out.parent.mkdir(exist_ok=True)
 ts=np.loadtxt(d/'scans.tsv',dtype='int64',usecols=0)
 n=20 if mode=='smoke' else len(ts)
 ref=balance/'full'/(k+'_Full')
 cfg=old/('smoke' if mode=='smoke' else 'full')/(k+'-input')
 env=dict(os.environ,LC_ALL='C',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',LD_LIBRARY_PATH='/opt/ros/noetic/lib',LD_PRELOAD='/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0',POINT_SEED=str(seed))
 for key in ['R9_AUDIT','R9_LEGACY','R9_SEED_ONLY','GEOMETRY','REPLAY85']:env.pop(key,None)
 if mode=='fixed':env['REPLAY85']=str(ref/'zero')
 exe=(old if full else root)/'build/causal'
 if not out.exists():
  print('START',out,flush=True)
  with out.with_suffix('.log').open('xb') as log:
   subprocess.run(['/usr/bin/time','-v','-o',out.with_suffix('.time'),exe,d,d/'map.pcd','H0c','0',out],env=env,cwd=cfg,stdout=log,stderr=subprocess.STDOUT,check=True)
 assert 'Exit status: 0' in out.with_suffix('.time').read_text()
 a=pd.read_csv(out/'frames.csv');hist=pd.read_csv(ref/'frames.csv')
 b=pd.read_csv(out/'desk.csv')
 ii=[0,n//2,n-1] if mode=='fixed' else np.arange(n)
 assert np.array_equal(a.frame,ii) and np.array_equal(b.timestamp,ts[ii])
 assert (out/'states').read_bytes()==(ref/'states').read_bytes()
 if full:
  assert (out/'zero').read_bytes()==(ref/'zero').read_bytes()
 else:
  assert np.array_equal(hist.points.iloc[ii],b.source) and (a.points==b.source).all()
  if mode=='fixed':
   z=[x.split() for x in out.with_suffix('.log').read_text().splitlines() if x.startswith('SUB ')]
   assert len(z)==27 and len(set((x[1],x[2]) for x in z))==27
   for _,i,label,num,digest in z:
    src={'P':'m1_centroid_ws','H':'m7_radix_ws','U':'m7_natural_ws'}[label[0]]
    h=pd.read_csv(Path.home()/src/'run/full'/(k+'_'+label)/'desk.csv',dtype={'id_hash':str})
    assert int(i) in ii and digest==h.id_hash.iloc[int(i)] and int(num)==int(h.source.iloc[int(i)])//2
  assert (b.compensated<=b.raw_count).all() and (b.compensated>=a.points).all()
  if mode!='full':
   assert (b.max_xyz<=1e-4).all() and b.group_ok.all()
   a.iloc[:,:8].join(b).to_csv(name+'_'+mode+'.csv',index=False)
 if mode!='fixed':
  assert np.isfinite(a.values).all() and (a.hits<=a.points).all() and (a.valid<=1).all()
  if mode=='smoke':assert a.valid.all()
  if mode=='full' and not full:
   pre=pd.read_csv(root/'smoke'/name/'frames.csv')
   cols='hits iter valid x y z qx qy qz qw'.split()
   assert np.array_equal(a.iloc[:20][cols].values,pre[cols].values)
 print('PASS',mode,name,len(a),flush=True)
import sys
for mode in sys.argv[1:]:
 for seed in [7]:
  for k in pairs:run(mode,k,seed)
