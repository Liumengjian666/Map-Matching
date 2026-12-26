from pathlib import Path
import sys,gzip
sys.path.insert(0,str(Path('../m4_rt').resolve()))
src=Path('../m4_rt/evaluate_rt.py').read_text()
exec(src.split(" if arm in ['Geo','Shuffle']")[0]+src[src.index(" f.to_csv"):src.index(" if arm=='A':")])
hist=Path('../m4_chart')
prev=pd.read_csv(hist/'EXPERIMENT_RESULTS.csv').set_index(['direction','arm'])
fig,axs=plt.subplots(4,2,figsize=(14,12),layout='constrained')
fig2,panels=plt.subplots(2,2,figsize=(12,6),layout='constrained')
fixed=[];maps=[];gates=[];segments=[];both=[];allrows=[]
for j,k in enumerate(pairs):
 ax=axs[:,j]
 m=json.loads((root/k/'contract.json').read_text())
 t,p,r=read_reference(root/m['query']/'lidar_poses.csv','Boreas');p-=m['origin']
 tab={arm:pd.read_csv(Path('../m4_open')/'archive'/(k+'_'+arm+'.csv.gz')) for arm in ['A','H0c']}
 tab['Surface']=pd.read_csv(hist/'archive'/(k+'_Surface.csv.gz'))
 for arm in ['Smooth','Zero']:
  name=k+'_'+arm;d=root/'full'/name
  measure(k,arm,ax)
  f=pd.read_csv(dst/(name+'.csv.gz'));v=pd.read_csv(d/'selection.csv')
  assert np.array_equal(f.fine,v.fine)
  f=tab[arm]=f.join(v.drop(columns='fine'))
  f.to_csv(dst/(name+'.csv.gz'),index=False,compression={'method':'gzip','mtime':0})
  (dst/(name+'_matrices.gz')).write_bytes(gzip.compress((d/'zero').read_bytes(),mtime=0))
  rows[k,arm].update(points=f.points.mean(),hits=f.hits.mean(),min_support=(f.hits/f.points).min(),iters=f['iter'].mean(),total_median=f.total_ms.median(),total_p95=f.total_ms.quantile(.95),qualified=f.qualified.sum(),direction_ms=f.selection_ms.median(),fine_share=f.fine.sum()/f.hits.sum(),changed_frames=(f.replaced>0).sum(),avg_parents=f.replaced.mean(),avg_mass=f.mass.mean(),avg_footprint=f.footprint.mean())
  runtime.append(dict(direction=k,arm=arm,subset='all',n=len(f),metric='selection_ms',**stats(f.selection_ms)))
  n,c,u,e,b=np.loadtxt(d/'map97')
  maps.append(dict(direction=k,arm=arm,parents=n,charts=c,pixels=u,mass_error=e,bytes=b,disk=(root/(k+'.cells')).stat().st_size))
 a=tab['A'];s=tab['Smooth'];y=tab['Zero']
 assert all(np.array_equal(z.stamp,t) and np.array_equal(z.points,s.points) for z in tab.values())
 for label,mask in [('all',np.ones(len(s),bool)),('A_event',a.event)]:
  if not mask.sum():continue
  l=(s.fine>0)&mask;h=(y.fine>0)&mask
  both.append(dict(direction=k,scope=label,n=mask.sum(),smooth=l.sum(),zero=h.sum(),overlap=(l&h).sum(),smooth_only=(l&~h).sum(),zero_only=(h&~l).sum()))
 ax[0].plot(*p[:,:2].T,'k--',label='Reference')
 seg={}
 for arm,f in tab.items():
  rec=rows[k,arm] if (k,arm) in rows else dict(direction=k,arm=arm,**prev.loc[k,arm].to_dict())
  allrows.append(rec)
  if arm!='A':
   ax[0].plot(f.x,f.y,label=arm)
   ax[1].plot(f.elapsed_s,f.error_m,label=arm,lw=.8)
   ax[2].plot(f.elapsed_s,f.along_m,label=arm,lw=.8)
  if arm in ('Smooth','Zero'):
   ax[3].plot(f.elapsed_s,100*f.fine/f.points,label=arm,lw=.8)
   panels[0,j].plot(f.elapsed_s,f.replaced,label=arm,lw=.7)
  if k=='west':
   sub=f[a.event];assert len(sub)==209
   seg[arm]=rms(sub.along_m.values)
   segments.append(dict(arm=arm,n=len(sub),along=seg[arm],ate=rms(sub.error_m.values),peak=sub.error_m.max(),updates=sub.valid.sum(),fine_frames=(sub.fine>0).sum()))
   if arm!='A':panels[1,0].plot(sub.elapsed_s,sub.along_m,label=arm)
 for z,label in zip(ax,['Horizontal (m)','3D error (m)','Along (m)','Nearest surface support (%)']):
  z.set_title(k+' / '+label);z.legend();z.grid(alpha=.25);z.set_xlabel('Easting (m)' if z==ax[0] else 'Time (s)')
  if k=='west' and z!=ax[0]:z.axvspan(s.elapsed_s[a.event].min(),s.elapsed_s[a.event].max(),color='red',alpha=.08)
 panels[0,j].set_title(k+' / replaced parents vs s')
 for arm in ['Off','Smooth','Zero']:
  folder=root/'fixed'/(k+'_'+arm)
  mat=np.loadtxt(folder/'frames.csv',delimiter=',',skiprows=1)
  for i,x in enumerate(mat):
   idx=int(x[0]);e=x[5:].reshape(4,4)[:3,3]-p[idx]
   fixed.append(dict(direction=k,arm=arm,frame=idx,points=x[2],it=x[3],hits=x[4],along=e@m['axis'],error=np.linalg.norm(e),**({} if arm=='Off' else pd.read_csv(folder/'selection.csv').iloc[i].to_dict())))
 for base in ['H0c','Surface','Zero']:
  v=rows[k,'Smooth'];ref=prev.loc[k,base] if base!='Zero' else rows[k,base]
  delta={q:100*(v[q]/ref[q]-1) for q in ['ate','rpe','along','core_median','core_p95']}
  event=100*(seg['Smooth']/seg[base]-1) if k=='west' else None
  gates.append(dict(direction=k,base=base,exposure=v['fine_frames']>0,precision=delta['ate']<=5 and delta['rpe']<=5 and delta['along']<=(-10 if k=='west' else 5) and (base=='Zero' or k!='west' or event<=-10),events=v['events']==0 and v['duration']<=ref['duration'],cost_check=base=='H0c',cost=delta['core_median']<=5 and delta['core_p95']<=5,event_pct=event,**{q+'_pct':val for q,val in delta.items()}))
d=pd.DataFrame(allrows);g=pd.DataFrame(gates)
for a,x in d[d.arm!='A'].groupby('arm'):panels[1,1].scatter(x.core_median,x.along,label=a)
for z in panels.flat:z.legend();z.grid(alpha=.3)
panels[1,0].set_title('West native event / along error (m) vs s')
panels[1,1].set_title('Along RMSE (m) vs core median (ms)')
fig.savefig('tracks.png',dpi=125);fig2.savefig('continuous.png',dpi=135)
for df,title in [(d,'EXPERIMENT_RESULTS'),(g,'GATES'),(pd.DataFrame(segments),'WEST_EVENT'),(pd.DataFrame(fixed),'FIXED_STATE'),(pd.DataFrame(maps),'MAP'),(pd.DataFrame(both),'OVERLAP'),(pd.concat([pd.read_csv(hist/'RUNTIME_RESULTS.csv').query("arm in ['A','H0c','Surface']"),pd.DataFrame(runtime)]),'RUNTIME_RESULTS')]:df.to_csv(title+'.csv',index=False)
verdict='BLOCKED' if not g.exposure.all() else ('PASS' if g[['precision','events']].all().all() and g.cost[g.cost_check].all() else 'FAIL')
Path('results.json').write_text(json.dumps(dict(verdict=verdict,ratio='Smooth/base - 1',gates=json.loads(g.to_json(orient='records')),results=json.loads(d.to_json(orient='records')),ROS1='NOT_RUN',Orin='NOT_RUN'),indent=2)+'\n')
for mode in ['fixed','smoke','full']:
 with (dst/(mode+'_logs.txt.gz')).open('wb') as fp,gzip.GzipFile(fileobj=fp,mode='wb',mtime=0) as out:
  for file in sorted((root/mode).rglob('*')):
   if not file.is_file() or (mode=='full' and file.name in ['zero','selection.csv','frames.csv']):continue
   out.write(str(file.relative_to(root)).encode()+b'\n'+file.read_bytes()+b'\n')
# Supplementary decomposition, no change to gates
audit=[]
for k in pairs:
 mask=pd.read_csv('../m4_open/archive/'+k+'_A.csv.gz').event.values
 for arm in ['H0c','Surface','Smooth','Zero']:
  folder={'H0c':Path('../m4_open/archive'),'Surface':hist/'archive'}.get(arm,dst)
  f=pd.read_csv(folder/(k+'_'+arm+'.csv.gz'))
  assert len(f)==len(mask)
  for region,w in [('native_event',mask),('other',~mask)]:
   if not w.any():continue
   part=f[w]; item=dict(direction=k,arm=arm,subset=region,n=len(part),along_sse=(part.along_m**2).sum(),along_rmse=rms(part.along_m),mean_hits=part.hits.mean(),no_update=sum(part.valid==0))
   if 'replaced' in part:
    use=part[part.replaced>0]
    item.update(active=len(use),fine_hit_frames=(use.fine>0).sum(),mean_mass_per_input_active=(use.mass.sum()/use.points.sum() if len(use) else None),no_move_active=(use.start==use.end).sum(),median_iter_active=use['iter'].median(),core_active=use.core_ms.median())
   audit.append(item)
pd.DataFrame(audit).to_csv('SEGMENT_DETAIL.csv',index=False)
# Failure accounting, shared time axis, never used by the tracker
details=[];times=[]
fig,axes=plt.subplots(3,1,figsize=(11,8),sharex=True,layout='constrained')
for k in pairs:
 data={arm:pd.read_csv(folder/(k+'_'+arm+'.csv.gz')) for arm,folder in [('Smooth',dst),('Zero',dst),('H0c',Path('../m4_open/archive')),('Surface',hist/'archive')]}
 first=lambda x: int(np.flatnonzero(x)[0]) if x.any() else len(x)
 stop=min(min(first(f.event),first(f.valid==0)) for f in data.values())
 for arm,f in data.items():
  hit=first(f.event);lost=first(f.valid==0)
  for desc,i in [('first_event',hit),('first_no_update',lost),('first_fine',first(f.fine>0)),('peak',f.error_m.idxmax()),('last',len(f)-1)]:
   if i==len(f):continue
   z=f.iloc[i]
   details.append(dict(direction=k,arm=arm,mark=desc,frame=i,t=z.elapsed_s,error=z.error_m,along=z.along_m,hits=z.hits,points=z.points,valid=z.valid,fine=z.fine,it=z['iter'],at_event_updates=f.valid[f.event].sum(),event_n=f.event.sum()))
  for scope,m in [('common_prefix',f.index<stop),('no_update',f.valid==0),('event_and_update',f.event&(f.valid==1))]:
   if m.sum():times.append(dict(direction=k,arm=arm,scope=scope,n=m.sum(),**stats(f.core_ms[m])))
  if k=='west':
   axes[0].plot(f.elapsed_s,f.error_m,label=arm)
   axes[1].plot(f.elapsed_s,f.hits/f.points,label=arm)
   axes[2].plot(f.elapsed_s,f.core_ms,label=arm,alpha=.75,lw=.65)
axes[0].set_yscale('log');axes[2].set_yscale('log')
for a,title in zip(axes,['3D error (m)','Support fraction','Core (ms)']):
 a.set_ylabel(title);a.grid(alpha=.2);a.legend(ncol=4);a.axvspan(88.66626,110.285888,color='red',alpha=.09)
axes[2].set_xlabel('West / time (s)')
fig.savefig('west.png',dpi=125)
pd.DataFrame(details).to_csv('FAILURE_TIMELINE.csv',index=False)
pd.DataFrame(times).to_csv('PAIRED_TIME.csv',index=False)
