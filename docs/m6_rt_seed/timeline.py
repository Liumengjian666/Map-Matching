from pathlib import Path
import numpy as np,pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
rows=[];times=[]
fig,axs=plt.subplots(2,2,figsize=(13,7),layout='constrained')
for i,k in enumerate(['east','west']):
 for j,m in enumerate(['A','H0c']):
  a=axs[i,j]
  f=pd.read_csv('archive/'+k+'_'+m+'.csv.gz')
  on=f.guided==1
  sel=f[on]
  support=f.hits/f.points
  a.plot(f.elapsed_s,f.historical_error,color='#808890',label='Original',lw=1)
  a.plot(f.elapsed_s,f.error_m,color='#216897',label='Guided',lw=1)
  a.scatter(sel.elapsed_s,sel.error_m,s=9,c='#e67922',label='Guide used')
  a.plot(f.elapsed_s,np.where(f.valid==0,.012,np.nan),color='red',lw=3,label='No update')
  a.axhline(.5,ls='--',lw=.8,color='black')
  a.set_yscale('symlog',linthresh=.1)
  a.set_title(k+'  /  '+m);a.set_xlabel('Time (s)');a.set_ylabel('Position error (m)')
  a.grid(alpha=.2);a.legend(fontsize=8,ncol=2)
  for label,mask in [('first',on),('worst_seed',f.index==((sel.seed_error-sel.prediction_error).idxmax() if len(sel) else -1)),('last',f.index==(sel.index[-1] if len(sel) else -1)),('event',f.event),('first_reject',f.valid==0),('zero_support',f.hits==0),('historical_event',f.historical_event)]:
   if not mask.any():continue
   loc=f.index[mask][0]
   times.append(dict(direction=k,arm=m,point=label,**f.loc[loc,'frame elapsed_s guided shift common prediction_error seed_error match_error valid hits points error_m historical_error'.split()].to_dict()))
  rows.append(dict(direction=k,arm=m,trigger=len(sel),worse_seed=sum(sel.seed_error>sel.prediction_error),worse_endpoint=sum(sel.match_error>sel.prediction_error),worse_post=sum(sel.error_m>sel.prediction_error),invalid=sum(f.valid==0),zero_hits=sum(f.hits==0),under250=sum(f.hits<250),supported_event=sum(f.event & (f.valid==1)),median_probe=f.probe_ms.median(),p95_probe=f.probe_ms.quantile(.95),overlap_gap=sum(on & f.imu_gap)))
fig.savefig('events.png',dpi=135)
pd.DataFrame(times).to_csv('TIMELINE.csv',index=False)
pd.DataFrame(rows).to_csv('TRIGGER_STATS.csv',index=False)
print(pd.DataFrame(rows).to_string(index=False))
print(pd.DataFrame(times)[['direction','arm','point','frame','elapsed_s','prediction_error','seed_error','error_m','hits']].round(3).to_string(index=False))
