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
  for arm in (['both'] if mode=='fixed' else ["Mass"]):
   out=r/mode/(k+'_'+arm)
   cfg=old/('smoke' if mode=='smoke' else 'full')/(k+'-input')
   env=dict(os.environ,LC_ALL='C',HEIGHT=str(r/(k+'.bin')),LD_PRELOAD='/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0')
   for name in ['OMIT_TANGENT','REPLAY','PEAK_SEED','GEOMETRY','R9_AUDIT','R9_LEGACY']:env.pop(name,None)
   env['ARM83']=arm
   if mode=='fixed':env['REPLAY']=str(ref/'zero')
   if not out.exists():
    print('START',out,flush=True);out.parent.mkdir(exist_ok=True)
    with out.with_suffix('.log').open('xb') as log:
     subprocess.run(['/usr/bin/time','-v','-o',out.with_suffix('.time'),r/('fixedbuild' if mode=='fixed' else 'build')/'causal',d,d/'map.pcd','H0c','0',out],env=env,cwd=cfg,stdout=log,stderr=subprocess.STDOUT,check=True)
   assert 'Exit status: 0' in out.with_suffix('.time').read_text()
   a=pd.read_csv(out/'detail.csv')
   assert np.isfinite(a.values).all()
   if mode=='fixed':
    prior=pd.read_csv('../m3_tangent_rt/'+k+'_fixed.csv')
    assert len(a)==6
    for col in ['id_hash','chosen','charts']:
     assert np.array_equal(a[col],prior[col]),(col,a[col],prior[col])
    assert np.array_equal(a.source_n,prior.input)
    a['frame']=prior.frame
    a['arm']=['Unit','Mass']*3
    def poses(path):
     return np.array([list(map(float,line.split(',')[1:])) for line in path.read_text().splitlines()[1:]])
    orig=poses(Path.home()/'m4_idt_ws/run/fixed'/out.name/'states')
    new=poses(out/'states')
    assert new.shape==orig.shape==(6,32)
    assert np.array_equal(new[:,:16],orig[:,:16])
    a['vs_id_max']=np.abs(new-orig[::2].repeat(2,axis=0)).max(axis=1)
    assert (a.vs_id_max.iloc[::2]<=1e-5).all()
    assert (a.fd<=1e-5).all()
    a.to_csv(k+'_fixed.csv',index=False)
    print('FIXED',k,'PASS',flush=True)
    continue
   z=pd.read_csv(out/'frames.csv')
   assert (out/'states').read_bytes()==(ref/'states').read_bytes()
   assert len(z)==len(a)==(20 if mode=='smoke' else n)
   assert np.isfinite(z.values).all()
   for key in ['points','frame','stamp','imu']:assert np.array_equal(z[key],hist[key][:len(z)])
   assert (z.points==a.source_n).all() and (z.valid==(z.hits>=250)).all()
   assert (z.hits<=a.chosen).all() and (a.chosen<=a.source_n).all()
   assert np.allclose(z[['mx','my','mz']],a[['tx','ty','tz']])
   assert (a.total_weight==a.source_n).all() and (a.hits84==z.hits).all()
   if arm=='Full':assert (out/'zero').read_bytes()==b''.join((ref/'zero').read_bytes().splitlines(True)[:len(z)])
   print('END',mode,k,arm,len(z),z.valid.sum(),a.chosen.mean(),flush=True)
   if mode=='smoke' and z.valid.sum()<10:blocked=True
 if blocked:raise SystemExit('BLOCKED')
