import sys,os,json,hashlib
from pathlib import Path
import numpy as np,pandas as pd
old=Path('/home/jian/m4_deskew_ws/run')
base=Path('/home/jian/m4_rt_ws/run')
sys.path.insert(0,str(old.parent/'docs/m4_rt'))
import launch
root=launch.root
launch.exe=root/'rtbuild/causal'
os.environ['PEAK_SEED']='1'
for k in launch.pairs:
 meta=json.loads((root/k/'contract.json').read_text())
 for name,h in meta['hashes'].items():
  assert hashlib.sha256((base/name).read_bytes()).hexdigest()==h
 assert hashlib.sha256((root/k/'map.pcd').read_bytes()).hexdigest()==json.loads((base/k/'map_receipt.json').read_text())['sha256']
 for name in ['imu.tsv','anchor.tsv','scans.tsv']:
  assert (root/k/name).read_bytes()==(base/k/name).read_bytes()
 ids=pd.read_csv(root/k/'identity.csv')
 assert len(ids)==meta['n']
 for stamp in ids.stamp:
  scan=root/k/(str(stamp//1000)+'.pcd')
  assert scan.is_file() and Path(str(scan)+'.time').is_file()
 print('assets verified',k,flush=True)
for mode in ['smoke','full']:
 for arm in ['A']:
  for k in launch.pairs:
   launch.run(mode,k,arm)
   key=k+'_'+arm
   d=root/mode/key
   x=pd.read_csv(d/'frames.csv',float_precision='round_trip')
   b=pd.read_csv(old/mode/key/'frames.csv',float_precision='round_trip')
   y=pd.read_csv(d/'desk.csv')
   z=pd.read_csv(d/'seed.csv')
   v=pd.read_csv(d/"validation.csv");assert len(v)==len(z) and (v.accepted==z.guided).all() and (v.held==v.proposed*1024).all()
   assert (d/'states').read_bytes()==(old/mode/key/'states').read_bytes()
   for col in ['points','imu','frame','stamp']:assert np.array_equal(x[col],b[col])
   ids=pd.read_csv(root/k/'identity.csv').iloc[:len(x)]
   assert np.array_equal(y.raw_count,ids.n) and np.array_equal(ids.age_ns,y.age_ns)
   assert np.allclose(ids.tmin,y.tmin) and np.allclose(ids.tmax,y.tmax)
   assert len(z)==len(x) and np.isfinite(z.values).all() and np.isfinite(y.values).all()
   assert np.array_equal(x.stamp,y.timestamp)
   assert np.allclose(z[['tx','ty','tz']].values,x[['px','py','pz']].values+np.c_[z.dx,z.dy,np.zeros(len(x))],rtol=0,atol=.00013)
   assert ((z.guided==0)|((z.common>=250)&(z.peak_score>z.center_score))).all()
   cols='px py pz mx my mz x y z qx qy qz qw valid hits'.split()
   ix=z.guided.cumsum()==0
   print('PRE',key,ix.sum(),'equal',np.array_equal(x.loc[ix,cols],b.loc[ix,cols]),'triggers',int(z.guided.sum()),flush=True)
   assert np.array_equal(x.loc[ix,cols],b.loc[ix,cols])
