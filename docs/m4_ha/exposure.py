"""Descriptive full-run plots and integrity checks after scoring."""
import numpy as np,pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from pathlib import Path
fig,axes=plt.subplots(3,2,figsize=(14,8),layout='constrained')
rows=[]
for i,k in enumerate(('east','west')):
 base=pd.read_csv('../m3_hv/archive/'+k+'_Plane.csv.gz')
 for arm,color in [('Random','#d68127'),('Direction','#156282')]:
  x=pd.read_csv('archive/'+k+'_'+arm+'.csv.gz')
  active=x.nonzero>0
  first=np.flatnonzero(active)[0] if active.any() else len(x)
  cols=['x','y','z','qx','qy','qz','qw','valid','id_hash']
  assert np.array_equal(x.stamp,base.stamp)
  assert (x[cols].iloc[:first]==base[cols].iloc[:first]).all().all()
  assert (x.err<=1e-8*x.total.clip(lower=1)).all()
  t=x.elapsed_s
  rows.append(dict(direction=k,arm=arm,n=len(x),first=first,active=sum(active),fraction=active.mean(),hits=x.hits.mean(),input_mean=x.points.mean(),id_mean=x.chosen.mean(),height_count=x.nonzero.sum(),ratio=x.kept.sum()/x.total.sum() if active.any() else None,allocation_median=x.alloc_ms.median(),allocation_p95=x.alloc_ms.quantile(.95),max_abs_check=x.err.max(),peak_m=x.error_m.max()))
  axes[0,i].plot(t,x.along_m*1000,color=color,label=arm,lw=.85,alpha=.85)
  axes[1,i].scatter(t[active],x.kept[active]/x.total[active],s=4,color=color,label=arm)
  axes[2,i].plot(t,(base.along_m**2-x.along_m**2).cumsum(),color=color,label=arm,lw=1)
 for ax,title in zip(axes[:,i],['Signed axial error (mm)','Initial directional score share on height points','Cumulative squared axial error saved vs Plane (m²)']):
  ax.grid(alpha=.25);ax.legend();ax.set_title(k+' / '+title)
 axes[2,i].set_xlabel('Elapsed (s)')
pd.DataFrame(rows).to_csv('EXPOSURE.csv',index=False)
fig.savefig('exposure.png',dpi=125)
