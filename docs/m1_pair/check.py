import pandas as pd,numpy as np,sys
from pathlib import Path
arms='R7 P7 P19 R19 R31 P31'.split()
def budget(p,fixed=False):
 fields='stamp_ns frame arm pool dense kept dense_kept digest extra_ms'
 if fixed:fields+=' solver_ms effective full_hash x y z qx qy qz qw'
 z=pd.read_csv(p/'budget.csv',names=fields.split(),float_precision='round_trip')
 assert (z.kept==z.pool//2).all()
 h=z[z.arm.str.startswith('P')]
 assert ((2*h.dense_kept-h.dense).abs()<=1).all()
 assert ((2*(h.kept-h.dense_kept)-(h.pool-h.dense)).abs()<=1).all()
 return z
def parity(a,f):
 b=pd.read_csv(f,float_precision='round_trip')
 for key in 'stamp_ns x y z qx qy qz qw selected_xyz_hash effective corrections'.split():
  assert np.array_equal(a[key],b[key]),(key,(a[key]!=b[key]).sum())
if __name__=='__main__':
 phase=sys.argv[1]
 for arm in (['X'] if phase=='fixed' else arms):
  p=Path('run')/phase/'shield'/arm
  a=pd.read_csv(p/'F.csv',float_precision='round_trip')
  assert a.corrections.isin([0,1]).all()
  z=budget(p,arm=='X')
  if arm=='X':
   parity(a,'/home/jian/m4_split_ws/run/main/shield/A/F.csv')
   assert np.array_equal(z.frame,np.repeat([0,40,80,119,159,199],6))
   assert np.array_equal(z.full_hash,a.selected_xyz_hash.values[z.frame])
   assert np.array_equal(z.pool,a.selected.values[z.frame])
   assert list(z.arm)==arms*6 and (z.effective>0).all()
   assert np.isfinite(z[['x','y','z','qx','qy','qz','qw']]).all().all()
  else:
   assert len(a)==len(z)==20 and np.array_equal(z.kept,a.selected)
   x=budget(Path('run/fixed/shield/X'),True)
   assert z.digest.iloc[0]==x[x.arm==arm].digest.iloc[0]
   assert np.isfinite(a[['x','y','z']]).all().all()
  print(phase,arm,len(z),z.kept.sum(),z.pool.sum(),a.corrections.sum())
 Path('run/'+phase+'.pass').touch()
