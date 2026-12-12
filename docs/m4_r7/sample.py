from pathlib import Path
import pandas as pd,numpy as np
old=Path('../m4_r6/eval.py').resolve()
exec(old.read_text().split('def rms')[0])
w=Path('../../run');w.mkdir(exist_ok=True)
rows=[]
for ds,src in data.items():
 c=P/'m4_r6_ws/run'/ds/'C'
 traj=pd.read_csv(c/'trajectory.csv',float_precision='round_trip')
 lay=pd.read_csv(c/'layers.csv')
 files=pd.read_csv(src/'scans.tsv',sep=r'\s+',header=None)
 t=files[0].values
 assert np.array_equal(t,traj.stamp_ns) and np.array_equal(t,lay.stamp_ns)
 good,p,r=truth(ds,t)
 sec=(t-t[0])/1e9
 idx=set(nearest(t-t[0],np.linspace(0,t[-1]-t[0],32 if ds in ('Boreas','FusionPortable','Slippage') else 16).astype('int64')))
 late=set(np.flatnonzero(sec>=908)) if ds=='Boreas' else set()
 floor=np.full(len(t),.04 if ds=='Boreas' else .01)
 if ds=='FusionPortable':
  rt,pos,_=read_reference(P/'p64_r3_q11_r5_ws/run/assets/official_corridor_day.txt',ds)
  ix=nearest(rt,t)
  floor=.02+2*abs(t-rt[ix])*1e-9*np.linalg.norm(np.gradient(pos,(rt-rt[0])*1e-9,axis=0)[ix],axis=1)
 target={'Boreas':src/'map.pcd','FusionPortable':P/'p64_r3_q11_r5_ws/run/corridor_complete/ndt_map_v015.pcd'}.get(ds,P/'p64_r3_q11_r5_t13_ws/run/iilabs_map/map.pcd')
 with open(w/(ds+'.in'),'w') as f:
  print(target,file=f)
  for i in sorted(idx|late):
   m=traj.filter(regex='^ndt[0-3][0-3]$').iloc[i].values
   assert lay.decision[i]=='FINE' and len(m)==16
   print(i,src/files[1][i],*m,file=f)
   rows.append([ds,i,t[i],sec[i],int(i in idx),int(i in late),min(4,1+int(4*sec[i]/sec[-1])),good[i],floor[i],*p[i],*lay.loc[i,['input','n1','n05','i05','delta_m']]])
 print(ds,len(idx),len(late),len(idx|late))
pd.DataFrame(rows,columns='ds frame ns t main late block valid floor x y z input n1 n05 it delta'.split()).to_csv(w/'offline.csv',index=False)
