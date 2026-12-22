import pandas as pd,numpy as np
from pathlib import Path
import matplotlib.pyplot as plt
fig,ax=plt.subplots(2,2,figsize=(13,7),layout='constrained')
rows=[]
for j,k in enumerate(['east','west']):
 def load(a):return pd.read_csv('archive/'+k+'_'+a+'.csv.gz')
 f,h=load('Linear'),load('H0c')
 stop=np.flatnonzero(f.valid==0)
 n=stop[0] if len(stop) else len(f)
 first=np.flatnonzero(f.event)[0] if f.event.any() else None
 for a,x in [('Linear',f),('H0c',h)]:
  z=x.iloc[:n]
  rows.append(dict(k=k,arm=a,common_prefix=n,event_start_frame=first,event_start_sec=x.elapsed_s[first] if first!=None else None,support_at_event=x.hits[first]/x.points[first] if first!=None else None,updates=x.valid.sum(),prefix_axial=np.mean(z.along_m**2)**.5,prefix_ate=np.mean(z.error_m**2)**.5,core_prefix=z.core_ms.median(),p95_prefix=z.core_ms.quantile(.95),core_rejected=x.core_ms[x.valid==0].median()))
  ax[0,j].plot(x.elapsed_s,x.error_m,label=a);ax[1,j].plot(x.elapsed_s,x.hits/x.points,label=a)
 for i in range(2):
  if n<len(f):ax[i,j].axvline(f.elapsed_s[n],color='red',ls=':',label='First rejected update')
  ax[i,j].legend();ax[i,j].grid(alpha=.3);ax[i,j].set_xlabel('Time (s)')
 ax[0,j].set_yscale('log');ax[0,j].set_title(k+' / position error (m)');ax[1,j].set_title(k+' / support fraction')
p=pd.DataFrame(rows);p.to_csv('BOUNDARY.csv',index=False);print(p.round(5).to_string(index=False));fig.savefig('support.png',dpi=115)
