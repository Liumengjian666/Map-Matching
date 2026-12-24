import pandas as pd,numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
d=pd.read_csv('EXPERIMENT_RESULTS.csv')
fig,axs=plt.subplots(2,2,figsize=(10,6),constrained_layout=True)
common=[]
for j,k in enumerate(['east','west']):
 a=d[d.direction==k].set_index('arm').loc[['HDL','A_raw','H0c_raw','A','H0c']]
 colors=['#a5431b','#958598','#88aaa2','#63508b','#007664']
 for i,(name,title) in enumerate([('ate','3D RMSE (m)'),('core_median','Median core (ms)')]):
  ax=axs[i,j];v=a[name]
  ax.bar(a.index,v,color=colors)
  for col,h in enumerate(v):ax.text(col,h*1.06,format(h,'.3f' if not i else '.1f'),ha='center')
  if not i:ax.set_yscale('log');ax.set_ylim(.025,15)
  else:ax.set_ylim(0,155)
  ax.set_title(k.title()+' / '+title)
 f,g=[pd.read_csv('archive/'+k+'_'+s+'.csv.gz') for s in ['HDL','H0c']]
 assert np.array_equal(f.stamp,g.stamp) and np.array_equal(f.points,g.points)
 for arm,x in [('HDL',f),('H0c',g)]:
  for mask,tag in [(~f.event,'outside HDL event'),(f.event,'HDL event')]:
   t=x.core_ms[mask];common.append([k,arm,tag,len(t),t.median(),t.quantile(.95)])
 print(k,len(f),f.imu_count.sum(),f.gap.sum(),f.converged.sum(),g.error_m.max())
pd.DataFrame(common,columns=['direction','arm','subset','n','median','p95']).to_csv('PAIRED_TIME.csv',index=False)
fig.savefig('control.png',dpi=155)
