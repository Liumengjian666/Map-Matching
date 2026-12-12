import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np,pandas as pd
from pathlib import Path
w=Path('../../run')
f=pd.read_csv('FRAMEWISE_SCALE_RESULTS.csv.gz')
s=pd.read_csv('FULL_LOCALIZATION_RESULTS.csv')
ms=pd.read_csv('MAP_HIERARCHY_RECEIPT.csv')
names=['FusionPortable','east','west','turn','Slippage','Boreas']
fig,a=plt.subplots(3,3,figsize=(15,12),constrained_layout=True)
for j,ds in enumerate(['FusionPortable','east','Boreas']):
 d=pd.read_csv(w/'full'/ds/'H1/grid.csv')
 d['split']=d.active>1
 for flag,c in [(False,'#b3c6cd'),(True,'#b53d12')]:
  h=d[d.split==flag]
  a[j,0].scatter(h.x+.5,h.y+.5,s=1 if j==2 else 3,color=c,label='subdivided' if flag else 'kept')
 a[j,0].set_aspect('equal');a[j,0].set(xlabel='Map x (m)',ylabel='Map y (m)',title=ds if j!=1 else 'IILABS DIFF')
 a[j,0].legend(markerscale=3)
 a[j,1].hist([d.k[~d.split],d.k[d.split]],bins=np.linspace(0,.34,55),color=['#658b9e','#b53d12'],stacked=True)
 a[j,1].axvline(.01,color='black',ls='--');a[j,1].set(yscale='log',xlabel='Raw complexity',ylabel='Parent count')
 a[j,2].bar(range(1,9),d.active.value_counts().reindex(range(1,9),fill_value=0),color=['#658b9e']+['#b53d12']*7)
 a[j,2].set(yscale='log',xlabel='Active leaves per legal parent',ylabel='Parent count')
fig.savefig('map.png',dpi=135);plt.close(fig)
for mode in ['trajectory','error','support','cost']:
 fig,axs=plt.subplots(2,3,figsize=(16,8),constrained_layout=True)
 for ds,ax in zip(names,axs.flat):
  ax.set_title(ds);ax.grid(alpha=.2)
  for arm,col in [('H0','#3879a8'),('H1','#ca512e')]:
   x=f[(f.dataset==ds)&(f.arm==arm)]
   if mode=='trajectory':
    ax.plot(x.state03,x.state13,label=arm,c=col,lw=1,ls='--' if arm=='H1' else '-');ax.set(xlabel='x (m)',ylabel='y (m)');ax.axis('equal')
   if mode=='error':
    ax.plot(x.t,x.ape,label=arm,c=col,lw=.85);ax.set(xlabel='Time (s)',ylabel='Position error (m)');ax.set_yscale('symlog',linthresh=.15)
   if mode=='support':
    ax.plot(x.t,x.hits/x.input,label=arm+' any',c=col,lw=1)
    if arm=='H1':ax.plot(x.t,x.fine/x.input,label='H1 fine',c='#268449',lw=.9)
    ax.set(ylim=(-.03,1.05),xlabel='Time (s)',ylabel='Fraction of input')
  if mode=='cost':
   for _,y in s[s.dataset==ds].iterrows():
    ax.scatter(y.core_ms,y.ATE,label=y.arm,s=58)
   ax.set(xlabel='Median core (ms)',ylabel='ATE (m)',yscale='log')
  ax.legend(loc='best',fontsize=8)
 fig.savefig(mode+'.png',dpi=130);plt.close(fig)
fig,ax=plt.subplots(figsize=(10,4),constrained_layout=True)
for arm in ['H0','H1']:
 z=f[(f.dataset=='Boreas')&(f.arm==arm)&(f.t>=908)]
 ax.plot(z.t,z.ape,label=arm)
ax.axhline(.5,color='k',ls=':');ax.set(xlabel='Time (s)',ylabel='Position error (m)',title='Boreas | 110 late scans');ax.legend();fig.savefig('late.png',dpi=140)
