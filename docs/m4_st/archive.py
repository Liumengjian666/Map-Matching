from pathlib import Path
import gzip,re,sys,json
import numpy as np,pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
root=Path('../../run').resolve()
rows=[];tim=[];onsets=[]
with gzip.open('RECEIPTS.gz','wb') as out:
 for mode in ['fixed','short','full']:
  for file in sorted((root/mode).rglob('*')):
   if not file.is_file():continue
   if file.name=='zero':
    (Path(mode)/(file.parent.name+'_matrices.gz')).write_bytes(gzip.compress(file.read_bytes(),mtime=0));continue
   if file.name.endswith('.csv') and mode!='fixed':continue
   out.write(str(file.relative_to(root)).encode()+b'\n'+file.read_bytes()+b'\n')
for mode in ['short','full']:
 dest=Path(mode);ev=pd.read_csv(dest/'EVENTS.csv')
 fig,axes=plt.subplots(3,3,figsize=(15,8),layout='constrained')
 for i,k in enumerate(['shield','east','west']):
  ax=axes[:,i];s=k=='shield'
  x=pd.read_csv(dest/(k+'.csv.gz'));t=x.time
  log=(root/mode/(k+'.time')).read_text()
  sec=0.
  for a in re.search(r'Elapsed .*?: (\S+)',log)[1].split(':'):sec=sec*60+float(a)
  rss=int(re.search(r'Maximum resident set size .*?: (\d+)',log)[1])/1024
  assert x['it'].between(1,20).all()
  runs=ev[(ev.scene==k)&(ev.arm=='S')]
  event=np.zeros(len(x),bool)
  for v in runs.itertuples():event|=(t>=v.start-1e-6)&(t<=v.end+1e-6)
  for label,mask in [('first_active',x.changed>0),('first_unknown',x.state=='UNKNOWN'),('event',event),('no_update',x.valid==0),('last',t==t.iloc[-1])]:
   ids=np.flatnonzero(mask)
   if not len(ids):continue
   j=ids[0]
   onsets.append(dict(mode=mode,scene=k,what=label,frame=j,**x.loc[j,'time state rank initial changed linear_hits valid axis_error position_error'.split()].to_dict()))
  for sub,mask in [('all',np.ones(len(x),bool)),('outside',~event),('event',event),('no_update',x.valid==0),('active',x.changed>0),('inactive',x.changed==0)]:
   a=x[mask]
   if a.empty:continue
   tim.append(dict(mode=mode,scene=k,subset=sub,n=len(a),mean=a.core_ms.mean(),median=a.core_ms.median(),p95=a.core_ms.quantile(.95),peak=a.core_ms.max(),analysis_ms=a.analysis_ms.median(),iterations=a['it'].mean(),selected=a.selected.mean(),effective=a.linear_hits.mean(),updates=a.valid.sum(),rss_mib=rss,process_hz=len(x)/sec))
  for arm,color in [('Off','#7b8794'),('F','#e79537'),('S','#17578e')]:
   a=pd.read_csv(dest/(k+'_'+arm+'_errors.csv')).dropna()
   ax[0].plot(a.time,abs(a.axis_error if s else a.position_error),color=color,label=arm,lw=1.1)
  ax[0].set_yscale('symlog',linthresh=.10);ax[0].axhline(2 if s else .5,c='k',ls=':',lw=.8)
  ax[0].set_title(k+' / '+('absolute axial' if s else '3D')+' error (m)');ax[0].legend()
  ax[1].plot(t,x.initial/x.selected,label='Supported',lw=1);ax[1].plot(t,x.changed/x.selected,label='Modified',lw=.9)
  ax[1].legend();ax[1].set_ylabel('ID fraction')
  ax[2].plot(t,x.core_ms,lw=.6);ax[2].set_ylabel('Core ms');ax[2].set_xlabel('Time (s)')
  for aa in ax:
   aa.grid(alpha=.2)
   for z in runs.itertuples():aa.axvspan(z.start,z.end,color='red',alpha=.08)
 fig.savefig(dest/'comparison.png',dpi=120)
pd.DataFrame(onsets).to_csv('ONSETS.csv',index=False)
pd.DataFrame(tim).to_csv('RESOURCES.csv',index=False)
