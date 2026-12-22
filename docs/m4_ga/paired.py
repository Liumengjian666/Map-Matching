"""Descriptive comparisons of complete timelines, never used online."""
from pathlib import Path
import numpy as np,pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
fig,axes=plt.subplots(3,2,figsize=(14,8),layout='constrained')
stats=[]
for i,k in enumerate(('east','west')):
 x=pd.read_csv('archive/'+k+'_GateAll.csv.gz')
 tt=x.elapsed_s
 active=x.nonzero>0
 first=np.flatnonzero(active)[0] if active.any() else len(x)
 axes[0,i].fill_between(tt,0,x.enabled,step='post',color='#017960')
 axes[0,i].set_title(k+' / height enabled')
 for name,folder,color in [('Plane','m3_hv','#555555'),('Off','m3_tangent_rt','#d08411'),('Direction','m4_ha','#4a83ad'),('Random','m4_ha','#b36fa9')]:
  a=pd.read_csv(Path('..')/folder/'archive'/(k+'_'+name+'.csv.gz'))
  assert np.array_equal(a.stamp,x.stamp)
  if name=='Plane':
   fields='x y z qx qy qz qw valid id_hash'.split()
   assert a[fields].iloc[:first].equals(x[fields].iloc[:first])
  axes[1,i].plot(tt,(a.along_m**2-x.along_m**2).cumsum(),label=name,color=color)
 axes[1,i].legend(ncol=2)
 axes[1,i].set_title('Cumulative axial squared error: control minus GateAll (m²)')
 axes[2,i].plot(tt,x.core_ms,label='Core',lw=.7)
 axes[2,i].plot(tt,x.gate_ms,label='Qualification',lw=.7)
 axes[2,i].set_yscale('log');axes[2,i].legend()
 axes[2,i].set_xlabel('Elapsed (s)');axes[2,i].set_title('Latency (ms, log scale)')
 for ax in axes[:,i]:ax.grid(alpha=.2)
 for label,mask in [('all',tt>=0),('height',active),('plane',~active)]:
  u=x[mask]
  stats.append(dict(scene=k,subset=label,n=len(u),first=first,chosen=u.chosen.mean(),initial=u.support.mean(),endpoint=u.hits.mean(),updates=u.valid.sum(),gate_median=u.gate_ms.median(),gate_p95=u.gate_ms.quantile(.95),core_median=u.core_ms.median(),core_p95=u.core_ms.quantile(.95)))
pd.DataFrame(stats).to_csv('EXPOSURE.csv',index=False)
fig.savefig('exposure.png',dpi=125)
