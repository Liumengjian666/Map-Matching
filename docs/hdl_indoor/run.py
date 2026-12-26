from pathlib import Path
import subprocess,os,sys,hashlib,re
import numpy as np,pandas as pd
P=Path.home();root=Path('../../run').resolve()
lib=P/'rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_051_runtime/devel/lib'
env=dict(LC_ALL='C',PATH='/usr/bin:/bin',HOME=str(P),OMP_NUM_THREADS='8',OPENBLAS_NUM_THREADS='1',LD_LIBRARY_PATH=str(lib)+':/opt/ros/noetic/lib',LD_PRELOAD='/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0')
src=dict(FusionPortable=P/'m8_full_ws/run/fp_complete')
for k in ['east','west','turn']:src[k]=P/'p64_r3_q11_r5_t11_ws/run/assets'/k/'full'
src['Slippage']=P/'m8_supplement_ws/run/iilabs_v2/full'
mr=pd.read_csv('../m4_r6/MAP_SCALE_RECEIPT.csv').query("arm=='A'").set_index('dataset')
subprocess.run(['sha256sum','--quiet','-c','INPUT.sha256'],check=True)
for mode in sys.argv[1:]:
 for (k,d),N in zip(src.items(),[5726,169,389,119,910]):
  path=P/('p64_r3_q11_r5_ws/run/corridor_complete/ndt_map_v015.pcd' if k=='FusionPortable' else 'p64_r3_q11_r5_t13_ws/run/iilabs_map/map.pcd')
  assert hashlib.sha256(path.read_bytes()).hexdigest()==mr.loc[k,'sha256']
  scans=[v.split() for v in (d/'scans.tsv').read_text().splitlines()]
  assert len(scans)==N and all((d/q).is_file() for t,q in scans)
  old=pd.read_csv(P/'m4_r9_ws/run/full'/k/'H0/trajectory.csv')
  baseline=pd.read_csv(P/'m4_r6_ws/run'/k/'A/trajectory.csv')
  cols=['stamp_ns','latest_imu_ns','imu_count','source']
  assert np.array_equal(old[cols],baseline[cols])
  assert np.array_equal(old.stamp_ns,[int(t) for t,q in scans])
  n=dict(fixed=-N,smoke=20,full=N)[mode]
  out=root/mode/k
  if mode=='full':assert (root/'smoke/PASS').is_file()
  if mode=='smoke':assert (root/'fixed/PASS').is_file()
  if not out.exists():
   print('START',mode,k,flush=True);out.mkdir(parents=True)
   with open(out/'log','xb') as log,open(out/'frames.csv','xb') as f:
    subprocess.run(['/usr/bin/time','-v','-o',out/'time',root/'hdl',d,str(n),path],stdout=f,stderr=log,env=env,check=True)
  assert 'Exit status: 0' in (out/'time').read_text()
  log=(out/'log').read_text()
  assert int(re.search(r'target (\d+)',log)[1])==mr.loc[k,'points']
  if mode=='fixed':
   rec=re.findall(r'FIX (\d+) (\d+) (\d+) (\d+) (\S+)',log)
   assert [int(a[0]) for a in rec]==[0,N//2,N-1]
   assert all(int(c)==old.source.iloc[int(i)] and float(e)<=1e-4 for i,r,c,h,e in rec)
   print(k,rec);continue
  x=pd.read_csv(out/'frames.csv')
  assert len(x)==n and np.array_equal(x[['stamp','imu','imu_count','points']],old[cols].iloc[:n])
  assert np.isfinite(x.values).all() and x.valid.eq(1).all()
  assert np.max(abs(np.linalg.norm(x[['qx','qy','qz','qw']],axis=1)-1))<.001
  if mode=='full':
   prefix=pd.read_csv(root/'smoke'/k/'frames.csv')
   print('prefix max m',np.linalg.norm(prefix[['x','y','z']].values-x[['x','y','z']].values[:20],axis=1).max())
  print('PASS',k,n,x.points.mean(),x.total_ms.median(),flush=True)
 (root/mode/'PASS').touch()
