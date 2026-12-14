import numpy as np,pandas as pd
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
f=pd.read_csv('TRAJECTORIES.csv.gz')
a=pd.read_csv('OUTCOMES.csv')
arms=['A','H0c','H1c']
colors=['#686666','#2767ad','#d74d24']
fig,h=plt.subplots(3,2,figsize=(12,8),sharex=True,sharey=True,constrained_layout=True)
for i,arm in enumerate(arms):
 for j,sign in enumerate([1,-1]):
  ax=h[i,j]
  for k,q in f[(f.arm==arm)&(f.shift_m==sign)].groupby('window'):
   q=q.dropna(subset=['axial'])
   ax.plot(q.s,q.axial,alpha=.65,lw=.9,color=colors[i],marker='.',ms=2)
  ax.axvspan(4,5,color='#fff4d4',zorder=-1);ax.axhspan(-.2,.2,color='#cdeddc',zorder=-1)
  ax.set_title(f'{arm} | {sign:+d} m');ax.grid(alpha=.16);ax.set_ylabel('Signed axis error (m)')
  if i==2:ax.set_xlabel('Time after shift (s)')
fig.savefig('errors.png',dpi=145);plt.close()
fig,h=plt.subplots(2,1,figsize=(10,4.6),constrained_layout=True)
for sign,ax in zip([1,-1],h):
 m=a[a.shift_m==sign].copy();m.loc[m.eligible==0,'success']=-1
 arr=m.pivot(index='arm',columns='window',values='success').loc[arms].values
 ax.imshow(arr,aspect='auto',cmap=ListedColormap(['#b6bac3','#edab90','#47b28d']),vmin=-1,vmax=1)
 ax.set_xticks(range(12));ax.set_xticklabels(range(1,13));ax.set_yticks(range(3));ax.set_yticklabels(arms)
 ax.set_title(f'{sign:+d} m | pass (green), miss (orange), insufficient reference (grey)')
 for (i,j),x in np.ndenumerate(arr):ax.text(j,i,{-1:'?',0:'miss',1:'pass'}[x],va='center',ha='center')
fig.savefig('pairs.png',dpi=140)
