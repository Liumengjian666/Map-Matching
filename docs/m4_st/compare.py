from pathlib import Path
import numpy as np,pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
p=Path('../m4_tproj/full')
s=Path('full')
a=pd.read_csv(p/'EXPERIMENT_RESULTS.csv')
b=pd.read_csv(s/'EXPERIMENT_RESULTS.csv')
z=pd.concat([a[a.arm=='P'],b[b.arm=='S']]).set_index(['scene','arm'])
fig,axes=plt.subplots(3,2,figsize=(13,8),layout='constrained')
rows=[]
for i,k in enumerate(['shield','east','west']):
 x=pd.read_csv(s/(k+'.csv.gz'))
 y=pd.read_csv(p/(k+'.csv.gz'))
 assert (x.time==y.time).all()
 rr=z.loc[k].loc['S'];base=z.loc[k].loc['P']
 rows.append(dict(scene=k,**{key+'_change_pct':100*(rr[key]/base[key]-1) for key in ['ate','along','relative','maximum','core','p95ms']},events=rr.events,duration=rr.duration,prior_multi=sum(y.state=='DEGENERATE_MULTI'),actual_multi=sum(x.state=='DEGENERATE_MULTI')))
 col='axis_error' if not i else 'position_error'
 for j,(u,name) in enumerate([(y,'P'),(x,'S')]):
  for ax in axes[i]:
   t=u.dropna(subset=[col]);ax.plot(t.time,t[col].abs(),label=name,alpha=.84,lw=1.1,ls=['-','--'][j])
 for ax in axes[i]:
  ax.grid(alpha=.2);ax.legend();ax.set_xlabel('Time (s)')
  ax.set_ylabel(k+(' |axial|' if not i else ' 3D')+' (m)')
 axes[i,0].set_title('All paired positions')
 if i!=2:
  multi=y[y.state=='DEGENERATE_MULTI']
  for tm in multi.time:axes[i,1].axvline(tm,color='grey',alpha=.22)
  end=multi.time.max()
  lo=end-(4 if i==0 else 2);hi=end+2
  axes[i,1].set_xlim(lo,hi)
  axes[i,1].set_title('Last multi-axis region in P (grey)')
 else:
  axes[i,1].clear()
  axes[i,1].plot(x.time,1000*(x.position_error-y.position_error))
  axes[i,1].set_title('West error difference S minus P (mm)')
  axes[i,1].set_xlabel('Time (s)')
pd.DataFrame(rows).to_csv('COMPARISON.csv',index=False)
fig.savefig('P_vs_S.png',dpi=120)
