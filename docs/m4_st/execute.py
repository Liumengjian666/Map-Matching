import sys,os,hashlib,json,subprocess
import pandas as pd,numpy as np
from pathlib import Path
h=Path.home();root=Path('../../run').resolve()
old=h/'m4_deskew_ws/run';t=h/'m3_tangent_rt_ws';s=h/'shield1_mechanism_ws/run'
def run(out,args,env,cwd):
 print(out,flush=True)
 if not out.exists():
  out.parent.mkdir(exist_ok=True,parents=True)
  with out.with_suffix('.log').open('xb') as f:
   subprocess.run(['/usr/bin/time','-v','-o',out.with_suffix('.time'),*args],env=env,cwd=cwd,stdout=f,stderr=subprocess.STDOUT,check=True)
 assert 'Exit status: 0' in out.with_suffix('.time').read_text()
 return pd.read_csv(out/'wp.csv')
assert float(Path('UNIT.txt').read_text().split()[1])<=1e-6
for k in ['east','west']:
 assert hashlib.sha256((t/'run'/(k+'.bin')).read_bytes()).hexdigest() in (t/'docs/m3_tangent_rt/MAP.log').read_text().split()
for mode in sys.argv[1:]:
 assert mode in ['fixed','short','full']
 if mode=='short':assert (root/'multi.ok').exists() and (root/'fixed.ok').exists()
 if mode=='full':assert json.load(open('results.json'))['short_pass']
 fixed=mode=='fixed'
 for k in ['shield','east','west']:
  out=root/mode/k
  env=dict(os.environ,TRACE=str(out/'wp.csv'),LC_ALL='C')
  for name in ['CHECK_MULTI','FIXED','OMIT_TANGENT','FIRST_AUDIT','M4_QUERY_TRACE','PEAK_SEED','GEOMETRY','REPLAY']:env.pop(name,None)
  if fixed:env['FIXED']='1'
  if k=='shield':
   env['OMP_NUM_THREADS']='8'
   out.parent.mkdir(exist_ok=True)
   if not out.exists():out.mkdir()
   # Shield expects a pre-created directory
   if not (out/'F.csv').exists():
    with out.with_suffix('.log').open('xb') as log:
     subprocess.run(['/usr/bin/time','-v','-o',out.with_suffix('.time'),root/'ukf_handoff',s/'shield1_cached.bag',s/'fixed/prior_ndt_15cm.pcd',s/'fixed/prior_bievr_observed.bin',h/'m4_shield1_ws/run/centroids.bin',h/'m4_handoff_ws/run/short/handoff.txt',out,'F','0' if mode=='full' else '200','8'],env=env,stdout=log,stderr=subprocess.STDOUT,check=True)
   assert 'Exit status: 0' in out.with_suffix('.time').read_text()
   assert (out/'common_state.txt').read_bytes()==(h/'m4_handoff_ws/run/full/common_state.txt').read_bytes()
   x=pd.read_csv(out/'F.csv',float_precision='round_trip');a=pd.read_csv(out/'wp.csv')
   b=pd.read_csv(h/'m4_keep_ws/run/fixed/shield/X/F.csv',float_precision='round_trip')
   assert len(x)==(2874 if mode=='full' else 200) and x.corrections.isin([0,1]).all()
   if fixed:
    ix=[0,40,80,119,159,199]
    assert np.array_equal(a['hash'],b.selected_xyz_hash.iloc[ix])
    for col in 'stamp_ns x y z qw qx qy qz selected effective corrections'.split():assert np.array_equal(x[col],b[col]),col
    assert np.allclose(x[['pred_x','pred_y','pred_z']],b[['pred_x','pred_y','pred_z']],atol=4e-5,rtol=0)
   else:assert len(a)==len(x) and np.array_equal(a.selected,x.selected)
   print(mode,k,len(x),a.state.value_counts().to_dict(),flush=True)
  else:
   d=old/k
   cfg=root/mode/(k+'-cfg');cfg.mkdir(parents=True,exist_ok=True)
   n=200 if mode=='short' else json.loads((d/'contract.json').read_text())['n']
   stamp=(d/'scans.tsv').read_text().split()[0]
   (cfg/'WINDOWS.csv').write_text(f'window,start,stop,stamp,count,dx,dy\n0,0,{n},{stamp},{n},0,0\n')
   env.update(HEIGHT=str(t/'run'/(k+'.bin')),LD_PRELOAD='/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0')
   if fixed:env['REPLAY']=str(old/'full'/(k+'_H0c')/'zero')
   a=run(out,[root/('fixedbuild' if fixed else 'build')/'causal',d,d/'map.pcd','H0c','0',out],env,cfg)
   detail=pd.read_csv(out/'detail.csv')
   assert len(a)==len(detail) and np.array_equal(detail.chosen,a.selected) and np.array_equal(a.initial,detail.seed_hits)
   if fixed:
    b=pd.read_csv(t/'docs/m3_tangent_rt'/(k+'_fixed.csv')).iloc[::2]
    assert np.array_equal(detail.id_hash,b.id_hash)
   else:
    base=t/'run/full'/(k+'_Off')
    x=pd.read_csv(out/'frames.csv')
    assert len(a)==n and (out/'states').read_bytes()==(base/'states').read_bytes()
    b=pd.read_csv(base/'frames.csv').iloc[:n]
    for col in ['stamp','imu','frame','points']:assert np.array_equal(b[col],x[col])
    assert np.isfinite(x.values).all() and (x.valid==(x.hits>=250)).all()
   print(k,len(a),a.state.value_counts().to_dict(),flush=True)
  assert np.isfinite(a[['sx','sy','sz','tx','ty','tz']]).all().all()
 (root/(mode+'.ok')).touch()
