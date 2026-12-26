import numpy as np,pandas as pd,matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from pathlib import Path
z=pd.read_csv('EXPERIMENT_RESULTS.csv').set_index(['direction','arm'])
fig,aa=plt.subplots(2,2,figsize=(12,7),layout='constrained')
arms=['HDL','HDLc','A','H0c']
colors=['#b3a798','#cc6d37','#54689d','#008371']
for j,k in enumerate(['east','west']):
 for ax,col,label in [(aa[0,j],'ate','3D RMSE (m)'),(aa[1,j],'core_median','Median core time (ms)')]:
  y=[z.loc[(k,v),col] for v in arms]
  ax.set_axisbelow(True);ax.grid(axis='y',alpha=.25)
  rect=ax.bar(arms,y,color=colors)
  if col=='ate':ax.set_yscale('log');ax.set_ylim(.04,16)
  else:ax.set_ylim(0,150)
  ax.bar_label(rect,fmt='%.4g',padding=3);ax.set_title(k.title()+' / '+label+(' / log axis' if col=='ate' else ''))
fig.savefig('comparison.png',dpi=135)
fig,ax=plt.subplots(2,1,figsize=(11,6),layout='constrained',sharex=True)
for v,c in zip(arms,colors):
 f=pd.read_csv((Path('archive') if v=='HDLc' else Path('../hdl_rt/archive'))/('west_'+v+'.csv.gz'))
 for a in ax:a.plot(f.sec,f.along_m,color=c,label=v,lw=.95)
for a in ax:
 a.grid(alpha=.2);a.axvspan(88.666260,110.285888,color='#999999',alpha=.15);a.set_ylabel('Along error (m)');a.legend(ncol=4)
ax[0].set_title('West / complete run');ax[1].set_title('Same timestamps / zoom to +/- 3 m');ax[1].set_ylim(-3,3);ax[1].set_xlabel('Time (s)')
fig.savefig('west.png',dpi=130)
