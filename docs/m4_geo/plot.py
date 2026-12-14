import pandas as pd,numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
f=pd.read_csv('TRAJECTORIES.csv.gz')
base=pd.read_csv('../m4_corridor/TRAJECTORIES.csv.gz')
fig,axs=plt.subplots(3,2,figsize=(13,8),layout='constrained')
for row,s in enumerate([0,1,-1]):
 g=f[(f.arm=='Geo')&(f.shift_m==s)]
 ax,b=axs[row]
 a=g[g.qualified==1]
 ax.plot(g.frame,g.ratio,'.',ms=2)
 ax.axhline(.1,color='grey',ls='--')
 ax.scatter(a.frame,a.ratio,s=48,facecolors='none',edgecolors='red')
 ax.set(ylabel=f'{s:+} m | min / max',ylim=(0,1))
 for name,df in [('H1c',base),('H0c',base),('Shuffle',f),('Geo',f)]:
  u=df[(df.arm==name)&(df.shift_m==s)]
  b.scatter(u.frame,u.axial,s={'Geo':3,'Shuffle':10,'H0c':22,'H1c':4}[name],label=name)
 for i in a.frame:b.axvline(i,c='r',lw=.8)
 b.set(ylabel='Axial error (m)')
axs[0,0].set_title('Plane geometry ratio | red rings: qualified')
axs[0,1].set_title('Strict pairs only | red lines: active frames')
axs[0,1].legend(ncol=4,fontsize=8)
for ax in axs[-1]:ax.set_xlabel('Scan index | separate windows')
fig.savefig('link.png',dpi=140)
fig,axes=plt.subplots(1,2,figsize=(11,4),layout='constrained')
sel=f[f.fine>0].pivot(index='frame',columns='arm',values='fine')
sel.plot.bar(ax=axes[0],rot=0)
axes[0].set(ylabel='Final nearest fine hits',title='Three active frames')
d=pd.read_csv('COMPARISON.csv').query("side=='both'")
for i,r in enumerate(d.itertuples()):
 axes[1].scatter(r.core_ms,r.axial)
 axes[1].annotate(r.arm,(r.core_ms,r.axial),xytext=(4,[5,5,4,4,21,-10][i]),textcoords='offset points')
axes[1].set(xlim=(10,66),ylim=(.39,.85),xlabel='Core median (ms)',ylabel='Axial RMSE (m)',title='Historical controls | not same batch')
fig.savefig('cost.png',dpi=140)
