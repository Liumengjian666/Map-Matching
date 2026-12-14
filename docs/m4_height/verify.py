from pathlib import Path
import sys,numpy as np,pandas as pd
out=Path('docs/m4_height')
old=Path('docs/m4_split')
def read_joint(p):
 return pd.read_csv(p/'joint.csv',names='stamp_ns frame mode dense ordinary tries accepted rejected submit iterations hash fit_x fit_y fit_z initial Hnorm'.split())
def verify(stage):
 p=Path('run')/stage/'shield'/('X' if stage=='fixed' else 'T')
 b=pd.read_csv(p/'F.csv',float_precision='round_trip')
 a=pd.read_csv(old/'F.csv.gz',float_precision='round_trip').iloc[:len(b)]
 assert len(b)==(20 if stage=='smoke' else 200)
 assert 'Exit status: 0' in (p/'resource.txt').read_text()
 assert b.corrections.isin([0,1]).all() and np.isfinite(b[['x','y','z','qx','qy','qz','qw']]).all().all()
 assert (a.stamp_ns==b.stamp_ns).all() and (b.selected_fine+b.selected_coarse==b.selected).all()
 if stage=='fixed':
  for k in 'selected_xyz_hash x y z qx qy qz qw corrections effective'.split():assert (a[k]==b[k]).all(),k
  f=pd.read_csv(p/'identity.csv',names='frame stamp_ns hash full dense ordinary actual H b loss H_group b_group loss_group H_all b_all loss_all'.split())
  assert f.frame.tolist()==[0,40,80,119,159,199]
  assert (f.full==f.dense+f.ordinary).all() and (f.full==f.actual).all()
  np.testing.assert_array_equal(a.selected_xyz_hash.values[f.frame],f['hash'].values)
  for k in ['H','b','loss']:
   for mode in ['group','all']:
    delta=f[k+'_'+mode]/np.maximum(1,f[k])
    print(k,mode,delta.max())
    assert (delta<=1e-8).all()
  f.to_csv(out/'FIXED.csv',index=False)
 else:
  j=read_joint(p)
  q=pd.read_csv(p/'shield.directions.csv')
  np.testing.assert_array_equal(q.frame[q.proposal==1],j.frame)
  np.testing.assert_array_equal(b.selected_xyz_hash.values[j.frame],j['hash'])
  np.testing.assert_array_equal(b.stamp_ns.values[j.frame],j.stamp_ns)
  np.testing.assert_array_equal(b.corrections.values[j.frame],j.submit)
  np.testing.assert_array_equal(b.effective.values[j.frame],j.dense+j.ordinary)
  assert j.submit.any() and (j.tries==j.accepted+j.rejected).all() and (j['mode']=='T').all()
  print(stage,len(b),len(j),j.submit.sum(),b.corrections.sum())
 if stage!='main':Path('run/'+stage+'.pass').touch()
if __name__=='__main__':verify(sys.argv[1])
