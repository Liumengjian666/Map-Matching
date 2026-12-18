import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
fonts=[x.name for x in font_manager.fontManager.ttflist if 'CJK' in x.name]
if fonts:plt.rcParams['font.family']=fonts[0]
plt.rcParams['axes.unicode_minus']=False
df=pd.read_csv('TRAJECTORIES.csv.gz')
s=pd.read_csv('COMPARISON.csv',index_col=[0,1])
fig,axs=plt.subplots(4,6,figsize=(15,8),sharex=True,sharey=True,layout='constrained')
for i,sg in enumerate([1,-1]):
 for w in range(12):
  ax=axs.flat[12*i+w]
  for arm,c in [('Shuffle','#c8721b'),('Peak','#146386')]:
   a=df[(df.arm==arm)&(df.window==w)&(df.shift_m==sg)]
   ax.plot(a.s,a.axial,'.',color=c,ms=3,label=arm)
  ax.fill_between([4,5],-.2,.2,color='#daf0dd')
  ax.set_title(f'{sg:+d} m   W{w:02d}',size=10)
  ax.grid(alpha=.17)
axs.flat[0].legend(fontsize=7)
fig.supylabel('Axial error (m)');fig.supxlabel('Time from intervention (s)');fig.suptitle('FusionPortable   /   Strict reference pairs only   /   Green = recovery band')
fig.savefig('windows.png',dpi=135)
arms=['A','H0c','H1c','Shuffle','Peak']
d=s.xs('both',level=1).loc[arms]
fig,axs=plt.subplots(2,2,figsize=(10,6),layout='constrained')
for ax,k,title in zip(axs.flat,['success','axial','events','core_ms'],['Recovered / 24','Axial RMSE (m)','Severe events','Median core time (ms)']):
 y=d[k]
 b=ax.bar(arms,y,color=['#8995a5']*3+['#c8721b','#146386'])
 ax.bar_label(b,fmt='%.3g');ax.set_ylim(0,max(y)*1.22);ax.set_title(title)
fig.suptitle('Controlled offsets (+1 m / -1 m)   |   Gray = historical')
fig.savefig('comparison.png',dpi=140)
