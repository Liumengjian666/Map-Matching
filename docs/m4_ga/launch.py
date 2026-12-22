import sys,json,os,hashlib,subprocess
from pathlib import Path
import pandas as pd,numpy as np
r=Path('../../run').resolve();old=Path.home()/'m4_deskew_ws/run';base=Path.home()/'m4_rt_ws/run'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
for k in ['east','west']:
 d=old/k;meta=json.loads((d/'contract.json').read_text())
 link=r/(k+'.bin')
 if not link.exists():link.symlink_to(Path.home()/'m3_tangent_rt_ws/run'/link.name)
 assert sha(link) in Path('../m3_tangent_rt/MAP.log').read_text().split()
 assert sha(d/'map.pcd')==json.loads((base/k/'map_receipt.json').read_text())['sha256']
 for name,h in meta['hashes'].items():assert sha(base/name)==h
 for name in ['imu.tsv','scans.tsv','anchor.tsv']:assert (base/k/name).read_bytes()==(d/name).read_bytes()
 for key in [k,meta['query']]:
  if not (r/key).exists():(r/key).symlink_to(old/key)
for mode in ['fixed','smoke','full']:
 blocked=False
 for k in ['east','west']:
  d=old/k
  n=json.loads((d/'contract.json').read_text())['n']
  ref=old/'full'/(k+'_H0c')
  hist=pd.read_csv(ref/'frames.csv')
  assert len(hist)==n and hist.valid.all()
  for arm in (['both'] if mode=='fixed' else ['GateAll']):
   out=r/mode/(k+'_'+arm)
   cfg=old/('smoke' if mode=='smoke' else 'full')/(k+'-input')
   env=dict(os.environ,LC_ALL='C',HEIGHT=str(r/(k+'.bin')),LD_PRELOAD='/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0')
   for name in ['OMIT_TANGENT','REPLAY','PEAK_SEED','GEOMETRY','R9_AUDIT','R9_LEGACY']:env.pop(name,None)
   env['OMIT_TANGENT']='1'
   env['ALLOC_LOG']=str(out/'allocation.csv')
   env.pop('DIRECTION',None)

   if mode=='fixed':env['REPLAY']=str(ref/'zero')
   if not out.exists():
    print('START',out,flush=True);out.parent.mkdir(exist_ok=True)
    with out.with_suffix('.log').open('xb') as log:
     subprocess.run(['/usr/bin/time','-v','-o',out.with_suffix('.time'),r/('fixedbuild' if mode=='fixed' else 'build')/'causal',d,d/'map.pcd','H0c','0',out],env=env,cwd=cfg,stdout=log,stderr=subprocess.STDOUT,check=True)
   assert 'Exit status: 0' in out.with_suffix('.time').read_text()
   a=pd.read_csv(out/'detail.csv')
   assert np.isfinite(a.values).all()
   v=pd.read_csv(out/'allocation.csv')
   assert np.array_equal(v.support,a.seed_hits)
   assert np.array_equal(v.enabled,v.state=='DEGENERATE_SINGLE')
   assert (v.nonzero<=v.support*v.enabled).all()
   assert (a.on==0).all()
   a=a.join(v)
   if mode=='fixed':
    assert len(a)==3
    prior=pd.read_csv('../m4_ha/'+k+'_fixed.csv').iloc[::2]
    for col in ['poolhash','state','chosen','id_hash','seed_hits','tangent']:
     assert np.array_equal(a[col],prior[col]),col
    idx=2*np.arange(3)+1-v.enabled.to_numpy()
    prev=pd.read_csv('../m3_hv/'+k+'_fixed.csv').iloc[idx]
    for col in ['id_hash','seed_hits','end_hits','iterations']:
     assert np.array_equal(a[col],prev[col]),col
    def mats(path):
     return np.array([list(map(float,line.split(',')[1:])) for line in path.read_text().splitlines()[1:]])
    orig=mats(Path.home()/'m3_hv_ws/run/fixed'/out.name/'states')[idx]
    mat=mats(out/'states')
    assert mat.shape==(3,32)
    a['matrix_diff']=np.abs(mat-orig).max(axis=1)
    assert (a.matrix_diff<=1e-5).all()
    a['frame']=prior.frame.values
    a['expected']=prev.arm.values
    a.to_csv(k+'_fixed.csv',index=False)
    print(k,a[['frame','expected','matrix_diff','nonzero']].to_dict('records'),flush=True)
    continue
   z=pd.read_csv(out/'frames.csv')
   assert (out/'states').read_bytes()==(ref/'states').read_bytes()
   assert len(z)==len(a)==(20 if mode=='smoke' else n)
   assert np.isfinite(z.values).all() and (a.on==int(arm=='F')).all()
   for key in ['points','frame','stamp','imu']:assert np.array_equal(z[key],hist[key][:len(z)])
   assert (z.hits==a.end_hits).all() and (z.points==a.input).all() and (z.valid==(z.hits>=250)).all()
   assert np.allclose(z[['mx','my','mz']],a[['tx','ty','tz']])
   assert a.iloc[0].id_hash==pd.read_csv('../m3_tangent_rt/'+k+'_fixed.csv').iloc[0].id_hash
   gate=int(((z.hits>=250)&(a.tangent>0)).sum())
   print('END',mode,k,arm,len(z),gate,z.valid.sum(),a.tangent.median(),flush=True)
   if mode=='smoke' and gate<10:blocked=True
 if blocked:raise SystemExit('BLOCKED')
