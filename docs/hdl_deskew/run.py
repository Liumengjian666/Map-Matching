import os,subprocess,hashlib,json,sys
import numpy as np,pandas as pd
from pathlib import Path
root=Path('../../run').resolve()
home=Path.home()
desk=home/'m4_deskew_ws/run'
lib=home/'rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_051_runtime/devel/lib'
subprocess.run(['sha256sum','--quiet','-c','INPUT.sha256'],check=True)
for mode in sys.argv[1:]:
 for k,N in [('east',2390),('west',1770)]:
  d=desk/k;n=dict(fixed=-N,smoke=20,full=N)[mode]
  out=root/mode/(k+'_HDLc');out.parent.mkdir(exist_ok=True)
  env=dict(LC_ALL='C',PATH='/usr/bin:/bin',HOME=str(home),OMP_NUM_THREADS='8',OPENBLAS_NUM_THREADS='1',LD_LIBRARY_PATH=str(lib)+':/opt/ros/noetic/lib',LD_PRELOAD='/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0')
  ids=pd.read_csv(d/'identity.csv')
  files=[line.split()[1] for line in (d/'scans.tsv').read_text().splitlines()]
  assert len(files)==len(ids)==N
  if mode=='fixed':
   for i in [0,N//2,N-1]:
    assert hashlib.sha256((d/(files[i]+'.time')).read_bytes()).hexdigest()==ids.sha256.iloc[i]
  if not out.exists():
   print('START',out,flush=True);out.mkdir()
   with open(out.with_suffix('.log'),'xb') as log,open(out/'frames.csv','xb') as f:
    subprocess.run(['/usr/bin/time','-v','-o',out.with_suffix('.time'),root/'hdl',d,str(n),out],stdout=f,stderr=log,env=env,check=True)
  assert 'Exit status: 0' in out.with_suffix('.time').read_text()
  z=pd.read_csv(out/'desk.csv')
  assert np.isfinite(z.values).all()
  ii=[0,N//2,N-1] if mode=='fixed' else np.arange(n)
  assert np.array_equal(z.frame,ii) and np.array_equal(z.stamp,ids.stamp.iloc[ii]) and np.array_equal(z.n,ids.n.iloc[ii])
  if mode!='full':assert z.max_diff_m.between(0,.0001).all()
  if mode=='fixed':
   assert z.delta_max.eq(0).all()
   print('PASS',mode,k,z.max_diff_m.max());continue
  x=pd.read_csv(out/'frames.csv')
  y=pd.read_csv(home/'classic_hdl_ws/run/full'/(k+'_HDL')/'frames.csv').iloc[:n]
  assert np.array_equal(x[['stamp','raw','imu','points','imu_count']],y[['stamp','raw','imu','points','imu_count']])
  assert len(x)==n and np.array_equal(z.age_ns,ids.age_ns.iloc[:n]) and np.array_equal(x.imu,x.stamp)
  assert np.isfinite(x.values).all() and x.valid.eq(1).all()
  assert np.max(abs(np.linalg.norm(x[['qx','qy','qz','qw']],axis=1)-1))<.001
  assert np.array_equal(x[['px','py','pz']].iloc[0],y[['px','py','pz']].iloc[0])
  if mode=='smoke':assert x.converged.any()
  if mode=='full':
   prefix=pd.read_csv(root/'smoke'/out.name/'frames.csv')
   print('prefix max m',np.linalg.norm(prefix[['x','y','z']].values-x[['x','y','z']].values[:20],axis=1).max())
  print('PASS',k,n,x.points.mean(),x.total_ms.median(),flush=True)
