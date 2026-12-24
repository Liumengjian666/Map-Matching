import numpy as np,pandas as pd
import matplotlib.pyplot as plt
fig,axs=plt.subplots(2,2,figsize=(12,6),layout='constrained')
rows=[]
for k,ax in zip(['east','west'],axs):
 c=pd.read_csv('archive/'+k+'_Cond.csv.gz');h=pd.read_csv('archive/'+k+'_H0c.csv.gz')
 on=c.qualified==1
 for col in ['along_m','across_m','vertical_m']:
  delta=c[col]**2-h[col]**2
  rows.append(dict(direction=k,axis=col,h0c=np.sqrt(np.mean(h[col]**2)),cond=np.sqrt(np.mean(c[col]**2)),delta_sum=delta.sum(),during=delta[on].sum(),outside=delta[~on].sum()))
  ax[0].plot(c.elapsed_s,delta.cumsum(),label=col)
 for tag in ['Gate','Cond','H0c']:
  f=pd.read_csv('archive/'+k+'_'+tag+'.csv.gz')
  ax[1].plot(f.elapsed_s,f.error_m,label=tag,lw=.7)
 for a in ax:
  a.fill_between(c.elapsed_s.to_numpy(),0,1,where=on.to_numpy(),transform=a.get_xaxis_transform(),alpha=.10)
  a.legend();a.grid(alpha=.2);a.set_xlabel('Time (s)')
 ax[0].set_title(k+' / cumulative squared-error difference (m²)')
 ax[1].set_title(k+' / 3D error (m)')
tab=pd.DataFrame(rows);print(tab);tab.to_csv('DIRECTIONAL.csv',index=False)
fig.savefig('direction.png',dpi=125)
