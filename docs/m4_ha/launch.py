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
  for arm in (['both'] if mode=='fixed' else ['Random','Direction']):
   out=r/mode/(k+'_'+arm)
   cfg=old/('smoke' if mode=='smoke' else 'full')/(k+'-input')
   env=dict(os.environ,LC_ALL='C',HEIGHT=str(r/(k+'.bin')),LD_PRELOAD='/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0')
   for name in ['OMIT_TANGENT','REPLAY','PEAK_SEED','GEOMETRY','R9_AUDIT','R9_LEGACY']:env.pop(name,None)
   env['OMIT_TANGENT']='1'
   env['ALLOC_LOG']=str(out/'allocation.csv')
   env.pop('DIRECTION',None)
   if arm=='Direction':env['DIRECTION']='1'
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
   assert np.array_equal(v.budget,(v.state=='DEGENERATE_SINGLE')*(v.support//2))
   assert (v.nonzero<=v.budget).all() and (v.kept<=v.total+1e-8).all()
   if mode!='fixed':assert (v.directional==int(arm=='Direction')).all()
   a=a.join(v)
   if mode=='fixed':
    assert len(a)==6 and not a.on.any()
    assert v.directional.tolist()==[0,1]*3
    for col in 'poolhash state budget total wx wy wz dx dy dz'.split():assert np.array_equal(v[col].values[::2],v[col].values[1::2])
    assert (v.kept.values[1::2]+1e-9>=v.kept.values[::2]).all()
    prev=pd.read_csv('../m3_hv/'+k+'_fixed.csv').iloc[1::2]
    for c in ['chosen','id_hash','seed_hits','tangent']:assert np.array_equal(prev[c],a[c].values[::2])
    assert np.allclose(a.loc[a.budget==0,['tx','ty','tz']],np.repeat(prev[['tx','ty','tz']].values,2,axis=0)[a.budget==0],atol=1e-5,rtol=0)
    a['arm']=['Random','Direction']*3
    for key in ['id_hash','seed_hits','tangent','input','chosen']:assert np.array_equal(a[key].values[::2],a[key].values[1::2])
    a['frame']=np.repeat([0,n//2,n-1],2);a.to_csv(k+'_fixed.csv',index=False)
    print(k,'matched pools',a.end_hits.tolist(),a.tangent.tolist(),flush=True)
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
