import numpy as np,pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from pathlib import Path
out=[]
fig,axs=plt.subplots(3,3,figsize=(14,10),constrained_layout=True)
for i,ds in enumerate(['FusionPortable','east','Boreas']):
 for arm in ['H0','H1']:
  f=Path('../../run/fixed')/ds/arm
  a=np.fromfile(f/'spectra','<f8').reshape(-1,16)
  assert np.isfinite(a).all()
  for fine in [False,True]:
   b=a[(a[:,0]>=0)==fine].T
   if not b.size:continue
   n=b[1];old=b[5:8];new=b[8:11];raw=b[2:5]
   assert np.allclose(new,np.maximum(raw,.01*raw[2])) and np.all(new>0)
   assert np.allclose(b[15]/b[14],np.sqrt(old.prod(0)/new.prod(0)))
   extra=(n-1)/n**2
   metrics=dict(N=n,add_m2=extra,add_over_mean=extra/raw.mean(0),add_gt_lmax=extra>raw[2],old_det=old.prod(0),new_det=new.prod(0),det_ratio=new.prod(0)/old.prod(0),Q_old=b[11],Q_new=b[12],Q_diff=b[13],peak_ratio=b[15]/b[14],numerical_rank_loss=raw[0]<=128*np.finfo(float).eps*np.maximum(1,raw[2]))
   for j in range(3):
    for label,arr in [('raw',raw),('old',old),('new',new)]:
     metrics[label+'_lambda'+str(j+1)]=arr[j]
     if label!='raw':metrics[label+'_sigma'+str(j+1)]=np.sqrt(arr[j])
    metrics['extra_gt_lambda'+str(j+1)]=extra>raw[j]
   ax=axs[i,int(fine)+(arm=='H1')]
   for arr,col,name in [(raw,'#aaaaaa','Raw'),(old,'#d55830','R8'),(new,'#136f91','R9')]:
    for j,ls in enumerate(['-',':','--']):
     x=np.sort(np.sqrt(arr[j].clip(0)))
     ax.plot(x,np.arange(1,len(x)+1)/len(x),color=col,ls=ls,label=name+' σ'+str(j+1),lw=1.4)
   ax.set(xscale='log',xlim=(1e-4,1),title=('DIFF' if ds=='east' else ds)+' '+arm+' / '+('0.5 m' if fine else '1 m'),xlabel='Std. dev. (m)',ylabel='Leaf CDF')
   if i==0:ax.legend(fontsize=7,ncol=3)
   for name,lo,hi in [('all',6,np.inf),('6',6,6),('7-10',7,10),('11-20',11,20),('21-50',21,50),('51+',51,np.inf)]:
    mask=(n>=lo)&(n<=hi)
    if not mask.any():continue
    for metric,values in metrics.items():
     x=values[mask].astype(float);idx=x.argsort();x=x[idx]
     for unit,weights in [('leaf',np.ones(len(x))),('point',n[mask][idx])]:
      z=weights.cumsum();q=x[z.searchsorted(z[-1]*np.array([.05,.5,.95]))]
      out.append(['DIFF' if ds=='east' else ds,arm+'→'+arm+'c',.5 if fine else 1,name,len(x),int(n[mask].sum()),unit,metric,np.average(x,weights=weights),*q,x.min(),x.max()])
pd.DataFrame(out,columns='map contrast scale bin leaves points weight metric mean p05 median p95 min max'.split()).to_csv('MAP_COVARIANCE_RECEIPT.csv',index=False)
fig.savefig('scale.png',dpi=145)
for ax in axs.flat:
 for line in ax.lines:
  line.set_xdata(np.square(line.get_xdata()))
  line.set_label(line.get_label().replace('σ','λ'))
 ax.legend(fontsize=7,ncol=3)
 ax.set(xlim=(1e-8,1),xlabel='Eigenvalue (m²)')
fig.savefig('eigenvalues.png',dpi=145)
