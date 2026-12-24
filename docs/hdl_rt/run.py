import os,subprocess,hashlib,json
import numpy as np,pandas as pd
from pathlib import Path
root=Path('../../run').resolve()
home=Path.home()
desk=home/'m4_deskew_ws/run'
lib=home/'rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_051_runtime/devel/lib'
for p,sha in [(lib/'libhdl_localization_nodelet.so','df69cf57b87ab5b53db7560d04ade85efd2a9e21d043d5c66a6af85c1ab702b7'),(lib/'libndt_omp.so','e274416abe31236910b5aa588e095cd3100dd77f348163ffddd29618bb8b82ff'),(desk/'build/causal','3a2823c0a11c994ced36ddb8503ce2a162f5c388e76623e98af66b085b42e169')]:
 assert hashlib.sha256(p.read_bytes()).hexdigest()==sha
for k in ['east','west']:
 d=desk/k
 for key in [k,json.loads((d/'contract.json').read_text())['query']]:
  if not (root/key).exists():(root/key).symlink_to(desk/key)
  assert (root/key).resolve()==(desk/key).resolve()
 for row in (d/'scans.tsv').read_text().splitlines():
  f=row.split()[1]
  assert (d/f).is_file() and (d/(f+'.time')).is_file()
def run(mode,k,arm):
 d=desk/k;n=20 if mode=='smoke' else dict(east=2390,west=1770)[k]
 out=root/mode/(k+'_'+arm);out.parent.mkdir(exist_ok=True)
 env=dict(LC_ALL='C',PATH='/usr/bin:/bin',HOME=str(home),OMP_NUM_THREADS='8' if arm=='HDL' else '1',OPENBLAS_NUM_THREADS='1',LD_LIBRARY_PATH=str(lib)+':/opt/ros/noetic/lib',LD_PRELOAD='/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0')
 native=arm=='HDL'
 cmd=[root/'hdl',d,str(n)] if native else [desk/'build/causal',d,d/'map.pcd','H0c','0',out]
 if not out.exists():
  print('start',out,flush=True)
  if native:out.mkdir()
  with open(out.with_suffix('.log'),'xb') as log,open(out/'frames.csv' if native else os.devnull,'wb') as f:
   subprocess.run(['/usr/bin/time','-v','-o',out.with_suffix('.time'),*cmd],stdout=f if native else log,stderr=log,env=env,cwd=desk/mode/(k+'-input'),check=True)
 assert 'Exit status: 0' in out.with_suffix('.time').read_text()
 x=pd.read_csv(out/'frames.csv');y=pd.read_csv(desk/'full'/(k+'_H0c')/'frames.csv').iloc[:n]
 assert len(x)==n and np.array_equal(x.stamp,y.stamp) and np.array_equal(x.imu,x.stamp)
 assert np.isfinite(x.values).all() and x.valid.eq(1).all()
 assert np.max(abs(np.linalg.norm(x[['qx','qy','qz','qw']],axis=1)-1))<.001
 assert np.allclose(x[['px','py','pz']].iloc[0],y[['px','py','pz']].iloc[0],atol=1e-6)
 if native:
  assert np.array_equal(x.raw,pd.read_csv(d/'identity.csv').n.iloc[:n])
  assert (x.points>0).all() and x.imu_count.sum()==sum(int(l.split()[0])<=int(x.stamp.iloc[-1]) for l in (d/'imu.tsv').read_text().splitlines())
  if mode=='smoke':assert x.converged.any()
 else:
  assert np.array_equal(x.points,y.points)
  print('max position delta',np.max(abs(x[['x','y','z']].values-y[['x','y','z']].values)))
 print('done',n,x.points.mean(),x.total_ms.median(),flush=True)
for mode in ['smoke','full']:
 for arm in ['HDL','H0c']:
  for k in ['east','west']:run(mode,k,arm)
