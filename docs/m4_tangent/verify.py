import pandas as pd,numpy as np
from pathlib import Path
r=Path('../../run')
h=Path.home()/'m4_handoff_ws/run/full'
base=pd.read_csv(h/'F.csv')
a,b=[pd.read_csv(r/k/'first.csv') for k in ['on','off']]
assert a.iloc[:,:-1].equals(b.iloc[:,:-1]) and a.id.is_unique and a.valid.sum()>0
assert (a.delta_norm>0).sum()>0 and (b.delta_norm==0).all()
print('initial selected / valid / nonzero tangent',len(a),a.valid.sum(),(a.delta_norm>0).sum())
cols='stamp_ns input selected selected_fine selected_coarse effective corrections pred_x pred_y pred_z x y z qx qy qz qw match_x match_y match_z'.split()
for name in ['on','off']:
 x=pd.read_csv(r/name/'F.csv')
 assert len(x)==20 and x.stamp_ns.equals(base.stamp_ns[:20]) and len(a)==x.selected[0]
 assert np.isfinite(x[cols]).all().all() and x.corrections.isin([0,1]).all()
 print(name,'max difference vs F', (x[cols]-base[cols][:20]).abs().max().to_dict())
 if name=='on':
  pred=['pred_x','pred_y','pred_z']
  np.testing.assert_array_max_ulp(x[pred].to_numpy('float32'),base[pred][:20].to_numpy('float32'),maxulp=1)
  exact=[c for c in cols if c not in pred]
  assert x[exact].equals(base[exact][:20])
  seed=x.iloc[0]
 else:
  fields='pred_x pred_y pred_z input selected'.split()
  assert seed[fields].equals(x.iloc[0][fields])
