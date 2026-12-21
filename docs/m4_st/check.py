from pathlib import Path
import gzip,sys,os
import pandas as pd,numpy as np
p=Path('../m4_tproj')
r=Path('../../run').resolve()
if sys.argv[1]=='fixed':
 src=p/'full/east_matrices.gz'
 with gzip.open(src,'rb') as f:(r/'history').write_bytes(f.read())
 sys.argv=['execute.py']
 exec(open('execute.py').read())
 out=r/'fixed/multi'
 cfg=r/'fixed/east-cfg'
 d=old/'east'
 env=dict(os.environ,TRACE=str(out/'wp.csv'),LC_ALL='C',FIXED='1',CHECK_MULTI='1',REPLAY=str(r/'history'),HEIGHT=str(t/'run/east.bin'),LD_PRELOAD='/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0')
 a=run(out,[r/'fixedbuild/causal',d,d/'map.pcd','H0c','0',out],env,cfg)
 b=pd.read_csv(p/'full/east.csv.gz')
 b=b[b.state=='DEGENERATE_MULTI']
 assert len(a)==16 and (a.state=='DEGENERATE_MULTI').all() and (a['rank']==0).all() and (a.changed==0).all()
 for col in 'initial selected sx sy sz'.split():assert np.allclose(a[col],np.repeat(b[col],2),rtol=0,atol=1e-6),col
 lines=(out/'states').read_text().splitlines()[1:]
 assert len(lines)==16 and all(x.split()[2:]==y.split()[2:] for x,y in zip(lines[::2],lines[1::2]))
 assert (a['hash'].values[::2]==a['hash'].values[1::2]).all()
 a['frame']=np.repeat(b.frame.values,2);a['forced_off']=[0,1]*8
 a.to_csv('MULTI.csv',index=False)
 for k in ['east','west','shield']:
  x=pd.read_csv(r/'fixed'/k/'wp.csv')
  y=pd.read_csv(p/'FIXED.csv');y=y[y.scene==k]
  for c in 'state rank selected initial changed hash'.split():assert np.array_equal(x[c],y[c]),c
  for c in 'sx sy sz tx ty tz'.split():assert np.allclose(x[c],y[c],atol=1e-8,rtol=0),c
 print('12 same states + 8 zero projection vs forced Off passed')
 (r/'multi.ok').touch()
else:
 rows=[]
 for k in ['shield','east','west']:
  x=pd.read_csv('full/'+k+'.csv.gz');y=pd.read_csv(p/('full/'+k+'.csv.gz'))
  m=np.flatnonzero(y.state=='DEGENERATE_MULTI')
  n=m[0] if len(m) else len(y)
  assert len(y)==len(x)
  assert ((x['rank']==1)==(x.state=='DEGENERATE_SINGLE')).all()
  c='x y z qx qy qz qw valid initial selected changed state'.split()
  same=(x[c]==y[c]).all(axis=1)
  first=np.flatnonzero(~same)
  rows.append(dict(scene=k,required=n,identical_prefix=first[0] if len(first) else len(y),changed_frames=(~same).sum(),passed=same[:n].all()))
 pd.DataFrame(rows).to_csv('PREFIX.csv',index=False)
 print(rows)
 assert all(i['passed'] for i in rows)
