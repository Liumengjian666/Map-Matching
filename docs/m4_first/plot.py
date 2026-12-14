import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pandas as pd
import numpy as np
f=pd.read_csv('TRAJECTORIES.csv.gz')
a=pd.read_csv('OUTCOMES.csv')
base=pd.read_csv('../m4_corridor/TRAJECTORIES.csv.gz')
b=pd.concat([base,f])
fig,axes=plt.subplots(3,1,figsize=(13,8),layout='constrained')
for ax,s in zip(axes,[0,1,-1]):
 for name,g in b[b.shift_m==s].groupby('arm'):
  ax.scatter(g.window*5+g.s,g.axial,s=4,label=name)
 for k in range(12):ax.axvspan(k*5+4,k*5+5,color='orange',alpha=.10)
 ax.axhspan(-.2,.2,color='green',alpha=.08)
 ax.set(ylabel=f'{s:+} m | axial error (m)',xticks=np.arange(0,61,5),xlim=(0,60))
axes[0].legend(ncol=4,markerscale=3)
axes[-1].set_xlabel('12 separate 5 s windows concatenated | dots: matched positions only | orange: final second')
fig.savefig('errors.png',dpi=145)
g=f[f.shift_m!=0].merge(a[['window','shift_m','success']],on=['window','shift_m'])
g['coarse']=-g.shift_m*g.coarse_ax_step
g['mixed']=-g.shift_m*g.mixed_ax_step
g['net']=g.coarse+g.mixed
g['opposed']=(g.coarse>0)&(g.mixed<0)
g['cancelled']=g.opposed&(g.net<=0)
g.groupby(['shift_m','window','success']).agg({'coarse':'median','mixed':'median','net':'median','opposed':'sum','cancelled':'sum','frame':'size','core_ms':['median',lambda x:x.quantile(.95)]}).to_csv('STEP_SUMMARY.csv')
fig,ax=plt.subplots(1,2,figsize=(11,4),layout='constrained')
v=g[g.success==0]
ax[0].scatter(v.coarse*100,v.mixed*100,s=6,alpha=.4)
x=np.array(ax[0].get_xlim())
ax[0].plot(x,-x,'k--',lw=1,label='net zero')
ax[0].axhline(0,c='grey',lw=.5)
ax[0].legend()
ax[0].set(xlabel='First step (cm)',ylabel='Mixed stage (cm)',title='13 failed trials | positive opposes injection')
d=pd.read_csv('COMPARISON.csv').query("side=='both'")
for r in d.itertuples():
 ax[1].scatter(r.core_ms,r.axial)
 ax[1].annotate(r.arm,(r.core_ms,r.axial),xytext=(4,4),textcoords='offset points')
ax[1].set(xlabel='Median core time (ms)',ylabel='Axial RMSE (m)',ylim=(.4,.9),title='Perturbed trials | historical controls')
fig.savefig('steps.png',dpi=145)
