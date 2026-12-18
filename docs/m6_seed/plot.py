from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
old=Path('/home/jian/m4_corridor_ws/docs/m4_corridor')
f=pd.concat([pd.read_csv(d/'TRAJECTORIES.csv.gz') for d in [Path('.'),old]])
s=pd.read_csv('EXPERIMENT_RESULTS.csv',index_col=[0,1])
arms=['H0c','H1c','G0','G1']
colors=['#59697e','#dc8433','#04765e','#2c65ad']
fig,axes=plt.subplots(2,3,figsize=(12,6),layout='constrained')
for row,(side,amp) in enumerate([('both','1.0'),('both09','0.9')]):
 for ax,k,title in zip(axes[row],['success','axial','core_ms'],['Recovered / 24','Axial RMSE (m)','Median core time (ms)']):
  y=s.xs(side,level=1).loc[arms,k]
  bars=ax.bar(arms,y,color=colors)
  ax.bar_label(bars,fmt='%.3g');ax.set_ylim(0,max(y)*1.25)
  ax.set_title('±'+amp+' m   /   '+title,fontsize=11)
fig.suptitle('FusionPortable   |   G0 = guided coarse     G1 = guided mixed')
fig.savefig('comparison.png',dpi=145)
for amp in [1,.9]:
 fig,axs=plt.subplots(4,6,figsize=(16,9),sharex=True,sharey=True,layout='constrained')
 for i,sg in enumerate([amp,-amp]):
  for w in range(12):
   ax=axs.flat[12*i+w]
   for k,c,m in zip(arms,colors,['x','+','.','1']):
    a=f[(f.arm==k)&(f.window==w)&(f.shift_m==sg)]
    ax.plot(a.s,a.axial,m,ms=4,color=c,label=k,alpha=.82)
   ax.fill_between([4,5],-.2,.2,color='#d8f1df')
   ax.set_title(f'{sg:+g} m    W{w:02d}',fontsize=10)
   ax.grid(alpha=.2)
 axs.flat[0].legend(fontsize=7,ncol=2)
 fig.supylabel('Axial error (m)');fig.supxlabel('Time from intervention (s)')
 fig.suptitle('Strict pairs   |   Green = last-second recovery band')
 fig.savefig(f'windows_{int(amp*10)}.png',dpi=120)
