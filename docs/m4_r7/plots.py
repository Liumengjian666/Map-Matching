import numpy as np,pandas as pd,matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
z=pd.read_csv('SAME_STATE_FINE_TERMINALS.csv')
groups={k:h for k,h in z[z.main==1].groupby('ds')}
groups['late']=z[z.late==1]
colors={'positive':'#008568','negative':'#bc343c','uncertain':'#8896aa'}
for mode in ['benefit','terminal','cost']:
 fig,axs=plt.subplots(2,4,figsize=(15,7),constrained_layout=True)
 for ax,(ds,h) in zip(axs.flat,groups.items()):
  g=h[h.valid]
  ax.set_title(ds+'  '+str(len(g))+'/'+str(len(h)))
  if mode=='cost':
   ax.scatter(h.t,h.fine_ms,s=12,color='#263f78',label='Full fine + check')
   ax.scatter(h.t,h.probe_ms,s=10,color='#bd6614',label='D probe only')
   ax.set(yscale='log',xlabel='Time (s)',ylabel='ms')
  else:
   for k,a in g.groupby('label'):
    ax.scatter(a.t if mode=='benefit' else a.step*1000,a.G*1e4,color=colors[k],s=19,alpha=.8)
   ax.axhline(0,color='black',lw=.7)
   ax.set(xlabel='Time (s)' if mode=='benefit' else 'Full translation step (mm)',ylabel='Squared error saved (cm²)')
  ax.grid(alpha=.2)
 leg=axs.flat[-1];leg.axis('off')
 if mode=='cost':leg.legend(*axs.flat[0].get_legend_handles_labels(),loc='center')
 else:
  for i,k in enumerate(colors):leg.text(.05,.75-i*.16,k,color=colors[k],fontsize=14)
  leg.text(.05,.14,'Positive gain favors fine.\nMissing references omitted.')
 fig.savefig(mode+'.png',dpi=135)
fig,ax=plt.subplots(figsize=(10,4),constrained_layout=True)
for i,(ds,h) in enumerate(groups.items()):
 g=h[h.valid];bottom=0
 for status in [True,False]:
  for label,col in colors.items():
   n=sum((g.D==status)&(g.label==label))
   if n:ax.bar(i,n/len(g),bottom=bottom,color=col,hatch='' if status else '//',edgecolor='white')
   bottom+=n/len(g)
ax.set_xticks(range(len(groups)));ax.set_xticklabels(list(groups))
ax.set(ylabel='Fraction of paired frames',title='D probe vs actual fine benefit | hatched = skip, solid = refine')
from matplotlib.patches import Patch
ax.legend(handles=[Patch(color=c,label=k) for k,c in colors.items()],loc='upper left',bbox_to_anchor=(1,1))
fig.savefig('probe.png',dpi=140)
