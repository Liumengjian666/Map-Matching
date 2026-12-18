import pandas as pd,numpy as np,sys
from pathlib import Path
def choice(p):
 return pd.read_csv(p/'choice.csv',names='stamp_ns frame mode status dense_hits eligible coarse diff bad fd steps hash x y z hits'.split(),float_precision='round_trip')
def parity(a,f):
 b=pd.read_csv(f,float_precision='round_trip')
 for key in 'stamp_ns x y z qx qy qz qw selected_xyz_hash effective corrections'.split():
  assert np.array_equal(a[key],b[key]),(key,(a[key]!=b[key]).sum())
if __name__=='__main__':
 phase=sys.argv[1]
 for arm in ('X' if phase=='fixed' else 'BC'):
  p=Path('run')/phase/'shield'/arm
  z=choice(p)
  a=pd.read_csv(p/'F.csv',float_precision='round_trip')
  assert a.corrections.isin([0,1]).all() and a.corrections.sum()>0
  assert np.isfinite(z[['x','y','z']]).all().all()
  assert np.array_equal(z['hash'],a.selected_xyz_hash.values[z.frame])
  assert (z.coarse<=z.eligible).all() and (z.coarse*19<=20*z.hits).all()
  print(arm,len(a),z.coarse.sum(),z.fd.max(),a.corrections.sum())
  if arm=='X':
   parity(a,'/home/jian/m4_split_ws/run/main/shield/A/F.csv')
   assert list(z.frame)==np.repeat([0,40,80,119,159,199],2).tolist()
   assert z.groupby('frame').coarse.nunique().max()==1 and z.fd.max()<1e-6 and z.coarse.sum()
  else:
   assert len(z)==len(a)==20 and np.array_equal(a.effective,z.hits)
 if phase=='smoke':Path('run/'+phase+'.pass').touch()
