from pathlib import Path
import numpy as np,pandas as pd,matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
d=pd.read_csv('THREE_DATASETS.csv')
names=['FusionPortable','east','west','turn','Slippage','Boreas_RT_east','Boreas_RT_west']
arms=['HDL','A','H0c'];colors=['#b0541e','#52579c','#008667']
fig,axes=plt.subplots(3,1,figsize=(12,9),layout='constrained',sharex=True)
for ax,col,label in zip(axes,['ATE','RPE','core_ms'],['3D RMSE (m)','1 s relative RMSE (m)','Median core time (ms)']):
 for j,(arm,color) in enumerate(zip(arms,colors)):
  y=[d[(d.dataset==k)&(d.arm==('HDLc' if arm=='HDL' and k.startswith('Boreas') else arm))][col].item() for k in names]
  ax.bar(np.arange(7)+(j-1)*.25,y,width=.24,color=color,label=arm)
 ax.set_yscale('log');ax.set_ylabel(label);ax.grid(axis='y',alpha=.22);ax.axvline(4.5,c='grey',ls=':');ax.legend(ncol=3)
axes[2].set_xticks(range(7),['Corridor','OMNI east','OMNI west','OMNI turn','Slippage','RT east','RT west'])
fig.suptitle('Per sequence / log scales   |   RT uses motion compensation in all three systems')
fig.savefig('comparison.png',dpi=140)
fig,axes=plt.subplots(5,3,figsize=(15,15),layout='constrained')
for i,k in enumerate(names[:5]):
 a,b,c=axes[i]
 for arm,color in zip(arms,colors):
  f=pd.read_csv(Path('archive')/(k+'_'+arm+'.csv.gz'))
  a.plot(f.x,f.y,label=arm,color=color,lw=1)
  b.plot(f.sec,f.error,color=color,lw=.85)
  c.plot(f.sec,f.core_ms,color=color,lw=.75)
 a.scatter(f.ref_x,f.ref_y,label='ref',s=1,c='#181818',alpha=.4)
 a.set_title(k+' / XY (m)');a.axis('equal');a.legend(fontsize=7,ncol=2)
 b.set_title('Position error (m) / time (s)');c.set_title('Core (ms) / time (s)')
 for ax in (b,c):
  ax.set_yscale('log');ax.grid(alpha=.2)
fig.savefig('tracks.png',dpi=125)
