from pathlib import Path
import sys,gzip
sys.path.insert(0,str(Path('../m4_rt').resolve()))
src=Path('../m4_rt/evaluate_rt.py').read_text()
exec(src.split(" if arm in ['Geo','Shuffle']")[0]+src[src.index(" f.to_csv"):src.index(" if arm=='A':")])
hist=Path('../m4_open')
prev=pd.read_csv(hist/'EXPERIMENT_RESULTS.csv').set_index(['direction','arm'])
fig,axs=plt.subplots(4,2,figsize=(14,12),layout='constrained')
fig2,panels=plt.subplots(2,2,figsize=(12,6),layout='constrained')
fixed=[];maps=[];gates=[];segments=[];both=[];allrows=[]
for j,k in enumerate(pairs):
 name=k+'_Flat';d=root/'full'/name;ax=axs[:,j]
 m=json.loads((root/k/'contract.json').read_text())
 t,p,r=read_reference(root/m['query']/'lidar_poses.csv','Boreas');p-=m['origin']
 measure(k,'Flat',ax)
 f=pd.read_csv(dst/(name+'.csv.gz')).join(pd.read_csv(d/'selection.csv'))
 f.to_csv(dst/(name+'.csv.gz'),index=False,compression={'method':'gzip','mtime':0})
 (dst/(name+'_matrices.gz')).write_bytes(gzip.compress((d/'zero').read_bytes(),mtime=0))
 rec=rows[k,'Flat'];rec.update(points=f.points.mean(),hits=f.hits.mean(),min_support=(f.hits/f.points).min(),iters=f['iter'].mean(),total_median=f.total_ms.median(),total_p95=f.total_ms.quantile(.95),qualified=f.qualified.sum(),direction_ms=f.selection_ms.median(),fine_share=f.fine.sum()/f.hits.sum())
 runtime.append(dict(direction=k,arm='Flat',subset='all',n=len(f),metric='selection_ms',**stats(f.selection_ms)))
 tab={arm:pd.read_csv(hist/'archive'/(k+'_'+arm+'.csv.gz')) for arm in ['A','H0c','Gate']}
 tab['Flat']=f;g=tab['Gate'];a=tab['A'];v=prev.loc[k,'Gate']
 assert all(np.array_equal(y.stamp,t) and np.array_equal(y.points,f.points) for y in tab.values())
 assert np.all(f.changed_pairs[f.qualified==0]==0)
 off=pd.read_csv(d/'offset.csv');off.to_csv(dst/(name+'_offset.csv.gz'),index=False,compression={'method':'gzip','mtime':0})
 np0,nl,err,space,num,fd=np.loadtxt(root/'fixed'/name/'cert')
 assert len(off)==nl and len(off.groupby(['x','y','z']))==np0
 maps.append(dict(direction=k,parents=np0,children=nl,points=off.n.sum(),abs_median_m=off.offset.abs().median(),max_m=off.offset.abs().max(),mean_error=err,extra_bytes=space,fd_count=num*6,relative_fd=fd))
 panels[0,j].hist(off.offset,bins=50);panels[0,j].set_title(k+' / child signed height (m)')
 ax[0].plot(*p[:,:2].T,'k--',label='Ref')
 for arm,y in tab.items():
  allrows.append(dict(direction=k,arm=arm,**prev.loc[k,arm].to_dict()) if arm!='Flat' else rec)
  if arm!='A':
   ax[0].plot(y.x,y.y,label=arm)
   ax[1].plot(y.elapsed_s,y.error_m,label=arm,lw=.8)
   ax[2].plot(y.elapsed_s,y.along_m,label=arm,lw=.8)
  if k=='west':
   sub=y[a.event];assert len(sub)==209
   segments.append(dict(arm=arm,n=len(sub),along=rms(sub.along_m.values),ate=rms(sub.error_m.values),peak=sub.error_m.max(),updates=sub.valid.sum()))
   if arm!='A':panels[1,0].plot(sub.elapsed_s,sub.along_m,label=arm)
 for label,mask in [('all',np.ones(len(f),bool)),('A_event',a.event)]:
  if not mask.sum():continue
  left=g.qualified.astype(bool)&mask;right=f.qualified.astype(bool)&mask
  both.append(dict(direction=k,scope=label,n=mask.sum(),gate=left.sum(),flat=right.sum(),overlap=(left&right).sum(),gate_only=(left&~right).sum(),flat_only=(right&~left).sum(),gate_fine=((g.fine>0)&mask).sum(),flat_fine=((f.fine>0)&mask).sum(),flat_exposed=((f.changed_pairs>0)&mask).sum(),both_fine=((g.fine>0)&(f.fine>0)&mask).sum()))
 for arm,y in [('Gate',g),('Flat',f)]:ax[3].plot(y.elapsed_s,y.qualified+(arm=='Flat')*1.2,label=arm,lw=.8)
 for z,label in zip(ax,['Horizontal (m)','3D error (m)','Along (m)','Gate flag / Flat shifted']):
  z.set_title(k+' / '+label);z.legend();z.grid(alpha=.25);z.set_xlabel('Easting (m)' if z==ax[0] else 'Time (s)')
  if k=='west' and z!=ax[0]:z.axvspan(88.66626,110.285888,color='red',alpha=.08)
 for arm in ['Gate','Flat']:
  folder=root/'fixed'/(k+'_'+arm)
  mat=np.loadtxt(folder/'frames.csv',delimiter=',',skiprows=1)
  for i,x in enumerate(mat):
   idx=int(x[0]);e=x[5:].reshape(4,4)[:3,3]-p[idx]
   fixed.append(dict(direction=k,arm=arm,frame=idx,points=x[2],it=x[3],hits=x[4],along=e@m['axis'],error=np.linalg.norm(e),pairs=pd.read_csv(folder/'selection.csv').changed_pairs[i]))
 changes={q+'_pct':100*(v[q]/rec[q]-1) for q in ['ate','rpe','along','core_median','core_p95']}
 if k=='west':changes['segment_pct']=100*(segments[-2]['along']/segments[-1]['along']-1)
 gates.append(dict(direction=k,exposure=(f.changed_pairs>0).any(),precision=changes['ate_pct']<=5 and changes['rpe_pct']<=5 and changes['along_pct']<=(-10 if k=='west' else 5) and changes.get('segment_pct',-10)<=-10,events=v.events==0 and v.duration<=rec['duration'],cost=changes['core_median_pct']<=5 and changes['core_p95_pct']<=5,**changes))
d=pd.DataFrame(allrows);g=pd.DataFrame(gates)
for a,x in d[d.arm!='A'].groupby('arm'):panels[1,1].scatter(x.core_median,x.along,label=a)
for z in panels[1]:z.legend();z.grid(alpha=.3)
panels[1,0].set_title('West native event / along error (m) vs s')
panels[1,1].set_title('Along RMSE (m) vs core median (ms)')
fig.savefig('tracks.png',dpi=125);fig2.savefig('height.png',dpi=135)
for df,title in [(d,'EXPERIMENT_RESULTS'),(g,'GATES'),(pd.DataFrame(segments),'WEST_EVENT'),(pd.DataFrame(fixed),'FIXED_STATE'),(pd.DataFrame(maps),'MAP'),(pd.DataFrame(both),'OVERLAP'),(pd.concat([pd.read_csv(hist/'RUNTIME_RESULTS.csv').query("arm in ['Gate','A','H0c']"),pd.DataFrame(runtime)]),'RUNTIME_RESULTS')]:df.to_csv(title+'.csv',index=False)
verdict='BLOCKED' if not g.exposure.all() else ('PASS' if g[['precision','events','cost']].all().all() else 'FAIL')
Path('results.json').write_text(json.dumps(dict(verdict=verdict,ratio='Gate/Flat - 1',gates=json.loads(g.to_json(orient='records')),results=json.loads(d.to_json(orient='records')),ROS1='NOT_RUN',Orin='NOT_RUN'),indent=2)+'\n')
with gzip.open('RECEIPTS.txt.gz','wb') as out:
 for mode in ['fixed','smoke','full']:
  for file in sorted((root/mode).rglob('*')):
   if file.name in ['grid.csv','zero'] and mode=='full':continue
   if file.is_file() and file.name!='grid.csv':out.write(str(file.relative_to(root)).encode()+b'\n'+file.read_bytes()+b'\n')
