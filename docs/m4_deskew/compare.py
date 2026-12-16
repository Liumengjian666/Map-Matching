import json, numpy as np,pandas as pd
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
a=Path('archive');b=Path('../m4_rt/archive')
old,new=[pd.read_csv(d/'RESULTS.csv').set_index(['direction','arm']) for d in [b,a]]
pre,post=[json.load(open(d/'events.json')) for d in [b,a]]
metrics=[];comp=[];candidates=[];cost=[]
fig,axes=plt.subplots(3,2,figsize=(12,10),constrained_layout=True)
for j,k in enumerate(['east','west']):
 labels=['A','H0c','Geo','Shuffle'];idx=np.arange(4)
 for arm in labels:
  name=k+'_'+arm;d=Path('../../run/full')/name
  x=pd.read_csv(d/'desk.csv');y=pd.read_csv(a/(name+'.csv.gz'))
  assert np.array_equal(x.timestamp,y.stamp)
  x.to_csv(a/(name+'_motion.csv.gz'),index=False,compression={'method':'gzip','mtime':0})
  m=old.loc[k,arm];n=new.loc[k,arm]
  extra=sum(not any(l<=r2 and h>=l2 for l2,r2 in pre[name]) for l,h in post[name])
  delta=dict(direction=k,arm=arm,new_events=extra,ate_change_pct=(n.ate/m.ate-1)*100,rpe_change_pct=(n.rpe/m.rpe-1)*100,core_p95_change_pct=(n.core_p95/m.core_p95-1)*100,old_duration=m.duration,duration=n.duration)
  comp.append(delta)
  for col in ['delta_mean','delta_max','age_ns','speed','omega','front_ms']:
   v=x[col];metrics.append(dict(direction=k,arm=arm,col=col,mean=v.mean(),median=v.median(),p95=v.quantile(.95),maximum=v.max()))
  if arm=='Geo':
   cost.append(delta['core_p95_change_pct']<=5 and delta['ate_change_pct']<=5 and delta['rpe_change_pct']<=5 and not extra and n.events<=m.events and n.duration<=m.duration)
   axes[2,j].plot(y.elapsed_s,x.delta_max,label='Max per sweep',lw=1)
   axes[2,j].plot(y.elapsed_s,x.delta_mean,label='Mean per sweep',lw=1)
   for t in y.elapsed_s[y.imu_gap]:axes[2,j].axvline(t,alpha=.13,color='red')
 for i,col in enumerate(['ate','core_p95']):
  for u,data in enumerate([old,new]):
   vals=data.loc[k].loc[labels,col]
   axes[i,j].bar(idx+(u-.5)*.38,vals,width=.38,label=['Original','Deskewed'][u])
  axes[i,j].set_xticks(idx);axes[i,j].set_xticklabels(labels);axes[i,j].set_yscale('log')
 for i,title in enumerate(['3D RMSE (m, log)','Core P95 (ms, log)','Geo point adjustment (m) vs time (s)']):
  axes[i,j].set_title(k+' / '+title);axes[i,j].legend();axes[i,j].grid(alpha=.15)
fig.savefig(a/'before_after.png',dpi=130)
pd.DataFrame(metrics).to_csv(a/'MOTION.csv',index=False);pd.DataFrame(comp).to_csv(a/'PAIRED.csv',index=False)
z=pd.read_csv(a/'COMPARISON.csv');s=pd.read_csv(a/'SUPPORT.csv')
exposed=all(new.loc[k,u].fine_frames>=20 for k in ['east','west'] for u in ['Geo','Shuffle']) and (s.loc[s.arm.isin(['Geo','Shuffle']),'diff']>0).all()
desk=all(cost) and any(r['arm']=='Geo' and r['old_duration']>0 and r['duration']<=.8*r['old_duration'] for r in comp)
gain=bool(z.noninferior.all() and z.no_added.all() and z.groupby('direction').gain.all().any())
obj=dict(plan=63,frames=int(new.n.sum()),execution='PASS',exposure=bool(exposed),motion_gate=bool(desk),joint_advantage=gain,overall='PASS' if exposed and desk and gain else 'FAIL',ros1='NOT_RUN',orin='NOT_RUN',fixes=0,results=new.reset_index().to_dict('records'))
Path('results.json').write_text(json.dumps(obj,indent=2))
print(pd.DataFrame(comp).round(2).to_string(index=False))
print(pd.DataFrame(metrics).query('arm=="Geo"').round(4).to_string(index=False))
