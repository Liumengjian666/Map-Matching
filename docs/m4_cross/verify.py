import numpy as np,pandas as pd,sys
from pathlib import Path
r=Path('../../run')
h=Path.home()/'m4_handoff_ws/run/full'
a=pd.read_csv(h/'A.csv')
n=int(sys.argv[1])
for k in 'XY':
 d=r/(str(n)+k)
 x=pd.read_csv(d/(k+'.csv'))
 y=pd.read_csv(d/'scale.csv')
 assert len(x)==len(y)==(n or 2874)
 assert x.stamp_ns.equals(a.stamp_ns[:len(x)]) and x.frame.equals(y.frame)
 assert x.input.equals(x.selected) and (x.iter<=35).all()
 assert (x.corrections==(x.effective>=250)).all()
 assert np.isfinite(x['x y z qx qy qz qw match_x match_y match_z'.split()]).all().all()
 assert np.isfinite(y.values).all() and (y.end<=y.start).all()
 assert (y.fine<=x.effective).all() and (k=='Y' or y.fine.sum()==0)
 cols=['pred_x','pred_y','pred_z','pred_vx','pred_vy','pred_vz','input']
 # Archived and current executables differ by one float32 ULP after propagation.
 np.testing.assert_array_max_ulp(x.loc[0,cols].to_numpy('float32'),a.loc[0,cols].to_numpy('float32'),maxulp=1)
 if k=='X': first=x.loc[0,cols]
 else: assert first.equals(x.loc[0,cols])
 if n==0:
  assert (d/'receipt.csv').read_bytes()==(h/'receipt.csv').read_bytes()
  cols='x y z qx qy qz qw match_x match_y match_z input corrections effective'.split()
  assert x[cols][:20].equals(pd.read_csv(r/('20'+k)/(k+'.csv'))[cols])
 print(k,len(x),x.corrections.sum(),x.effective.min(),y.fine.sum(),x.core_ms.median())
