import sys,os,json
from pathlib import Path
sys.path.insert(0,str(Path('../m4_rt').resolve()))
import launch
import numpy as np,pandas as pd
root=launch.root
launch.exe=root/'build/causal'
old=Path.home()/'m4_rt_ws/run'
for k in launch.pairs:
 t=launch.pairs[k][1]
 if not (root/t).exists():(root/t).symlink_to(old/t)
 meta=json.loads((root/k/'contract.json').read_text())
 assert len(pd.read_csv(root/k/'identity.csv'))==meta['n']
for mode in ['smoke','full']:
 for arm in ['A','H0c','Geo','Shuffle']:
  for k in launch.pairs:
   launch.run(mode,k,arm)
   key=k+'_'+arm
   d=root/mode/key
   x=pd.read_csv(d/'frames.csv');y=pd.read_csv(d/'desk.csv')
   orig=pd.read_csv(old/mode/key/'frames.csv')
   assert np.array_equal(x.points,orig.points)
   assert np.array_equal(x.stamp,y.timestamp)
   assert np.isfinite(y.values).all()
   assert (d/'states').read_bytes()==(old/mode/key/'states').read_bytes()
   ids=pd.read_csv(root/k/'identity.csv').iloc[:len(x)]
   assert np.array_equal(y.raw_count,ids.n) and np.array_equal(ids.age_ns,y.age_ns)
   assert np.allclose(ids.tmin,y.tmin) and np.allclose(ids.tmax,y.tmax)
