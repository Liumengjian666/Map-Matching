from pathlib import Path
import numpy as np,pandas as pd
base=Path('../../run')
z=pd.read_csv('../m4_r7/SAME_STATE_FINE_TERMINALS.csv',float_precision='round_trip')
for ds in ['FusionPortable','east','west','turn','Boreas']:
 a=z[z.ds==ds]
 g=a[a.main==1].iloc[[0,8]]
 if ds=='Boreas':g=pd.concat([g,a[a.late==1].iloc[[0,55]]])
 rows=Path('/home/jian/m4_r7_ws/run/'+ds+'.in').read_text().splitlines()[1:]
 with open(base/(ds+'.in'),'w') as f:
  for i in g.frame: print(next(r for r in rows if int(r.split()[0])==i),file=f)
