import numpy as np,pandas as pd
from pathlib import Path
from itertools import groupby
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
rows=[]
fig,ax=plt.subplots(3,2,figsize=(13,8),constrained_layout=True)
for j,k in enumerate(['east','west']):
 d=Path('../../run/full')/k
 f=pd.read_csv(d/'frames.csv');u=pd.read_csv(d/'fixes.csv');q=pd.read_csv('archive/'+k+'.csv.gz')
 age=(f.mid.values-f.mid.values[f.fix_i.clip(lower=0)])*1e-9
 age[f.localized==0]=np.nan
 s=(f.mid-f.mid.iloc[0])*1e-9
 assert (q.mid==f.mid).all()
 ix=f.imu.eq(0)
 longest=max([sum(1 for _ in g) for val,g in groupby(u.accepted) if not val] or [0])
 dur=np.diff(np.r_[u.finish[u.accepted==1],f.elapsed.iloc[-1]])
 late=f.queue_ms>100
 rows.append(dict(direction=k,empty_groups=int(ix.sum()),queue_over100ms=int(late.sum()),delay_over100ms=int((f.delay_ms>100).sum()),end_queue_ms=f.queue_ms.iloc[-1],rejected=int((u.accepted==0).sum()),longest_reject=longest,max_applied_age_s=np.nanmax(age),last_accept_source=int(u.i[u.accepted==1].iloc[-1]),end_age_s=age[-1],max_accept_or_end_interval_s=max(dur),end_error=q.FAST_m.iloc[-1],local_frames=int((f.used>0).sum())))
 ax[0,j].plot(s,q.FAST_m,label='FAST-LIO Localization',color='#bb3f26');ax[0,j].plot(s,q.H0c_m,label='H0c',color='#007666')
 ax[0,j].axhline(.5,ls=':',color='k');ax[0,j].legend();ax[0,j].set_title(k.title())
 ax[1,j].scatter(u.finish,u.fitness,s=11,c=np.where(u.accepted,'#007666','#bb3f26'));ax[1,j].axhline(.95,ls=':',color='k')
 ax[2,j].plot(s,age,color='#37519a');ax[2,j].set_xlabel('Time (s)')
 for l,key in enumerate(['3D error (m)','ICP fitness','Correction age (s)']):
  ax[l,j].set_ylabel(key);ax[l,j].grid(alpha=.25)
  for a in s[ix]:ax[l,j].axvline(a,c='gray',lw=.4,alpha=.55)
pd.DataFrame(rows).to_csv('COVERAGE.csv',index=False)
fig.savefig('updates.png',dpi=135)
