from pathlib import Path
import sys,gzip
sys.path.insert(0,str(Path('../m4_rt').resolve()))
src=Path('../m4_rt/evaluate_rt.py').read_text()
exec(src.split(" if arm in ['Geo','Shuffle']")[0]+src[src.index(" f.to_csv"):src.index(" if arm=='A':")])
old=Path.home()/'m4_deskew_ws/run/full'
hist=pd.read_csv('../m4_open/EXPERIMENT_RESULTS.csv').set_index(['direction','arm'])
fig,axs=plt.subplots(3,2,figsize=(14,10),layout='constrained')
fixed=[]; intervals=[]; gates=[]
for j,k in enumerate(pairs):
 m=json.loads((root/k/'contract.json').read_text())
 t,p,r=read_reference(root/m['query']/'lidar_poses.csv','Boreas')
 p-=m['origin']
 ax=axs[:,j]
 ax[0].plot(*p[:,:2].T,'k--',label='Reference')
 for arm in ['A','H0c','H1c','Gate','Cond']:
  name=k+'_'+arm
  old=Path.home()/('m4_open_ws/run/full' if arm in ['H1c','Gate'] else 'm4_deskew_ws/run/full')
  folder=root/'full'/name
  if arm in ['A','H0c','H1c','Gate'] and not folder.exists():folder.symlink_to(old/name)
  if arm in ['A','H0c','H1c','Gate'] and not folder.with_suffix(".time").exists():folder.with_suffix(".time").symlink_to(old/(name+".time"))
  measure(k,arm,ax)
  f=pd.read_csv(dst/(name+'.csv.gz'))
  assert np.array_equal(f.stamp,t)
  rec=rows[k,arm]
  if arm in ['A','H0c','H1c','Gate']:
   for field in ['ate','along','rpe','duration','core_median']:assert abs(hist.loc[(k,arm),field]-rec[field])<1e-8
  if arm=='Cond':
   tag='Full' if arm=='H0c' else arm
   mat=np.loadtxt(root/'fixed'/(k+'_'+tag)/'frames.csv',delimiter=',',skiprows=1)
   for x in mat:
    idx=int(x[0]);err=x[5:].reshape(4,4)[:3,3]-p[idx]
    fixed.append(dict(direction=k,arm=arm,frame=idx,points=x[2],iterations=x[3],hits=x[4],axial=err@m['axis'],error=np.linalg.norm(err)))
  if arm in ['Gate','Cond']:
   v=pd.read_csv(folder/'selection.csv')
   assert (f.fine[v.qualified==0]==0).all()
   rec.update(qualified=v.qualified.sum(),direction_ms=v.selection_ms.median())
   f=f.join(v)
   runtime.append(dict(direction=k,arm=arm,subset='all',n=len(f),metric='selection_ms',**stats(v.selection_ms)))
   f.to_csv(dst/(name+'.csv.gz'),index=False,compression={'method':'gzip','mtime':0})
  rec['fine_share']=f.fine.sum()/f.hits.sum()
  rate=f.hits/f.points
  rec.update(points=f.points.mean(),hits=f.hits.mean(),min_support=rate.min(),iters=f['iter'].mean(),total_median=f.total_ms.median(),total_p95=f.total_ms.quantile(.95))
  if k=='west':
   mask=f.elapsed_s.between(88.666,110.286)
   intervals.append(dict(arm=arm,n=mask.sum(),along=rms(f.along_m[mask]),ate=rms(f.error_m[mask]),peak=f.error_m[mask].max(),min_support=rate[mask].min(),updates=f.valid[mask].sum()))
  ax[0].plot(f.x,f.y,label=arm)
  for a,key in zip(ax[1:],['error_m','along_m']):a.plot(f.elapsed_s,f[key],label=arm,lw=.75)
  if arm=='Cond':
   (dst/(name+'_matrices.gz')).write_bytes(gzip.compress((folder/'zero').read_bytes(),mtime=0))
 for i,label in enumerate(['Path (m)','3D error (m)','Along (m)']):
  ax[i].set_title(k+' / '+label);ax[i].grid(alpha=.25);ax[i].legend();ax[i].set_xlabel('Time (s)' if i else 'Easting (m)')
  if i and k=='west':ax[i].axvspan(88.666,110.286,color='red',alpha=.1)
 ax[1].axhline(.5,color='black',ls='--',lw=.7)
 a=rows[k,'Cond'];h=rows[k,'H0c'];c=rows[k,'H1c']
 refs={arm:rows[k,arm] for arm in ['H0c','H1c','A']}
 gates.append(dict(direction=k,exposure=a['fine_frames']>=20,
   noninferior=all(a[q]<=1.05*y[q] for y in refs.values() for q in ['ate','along','rpe']),
   events=a['events']==0,gain=a['along']<=.9*min(h['along'],c['along']),
   west_interval=k!='west' or (intervals[-1]['n']==209 and intervals[-1]['along']<=1.05*intervals[1]['along']),
   cost=all(a[q]<=1.05*rows[k,'Gate'][q] for q in ['core_median','core_p95']),
   **{q+'_'+arm+'_pct':100*(a[q]/y[q]-1) for arm,y in refs.items() for q in ['along','ate','rpe','core_median','core_p95']}))
fig.savefig('comparison.png',dpi=120)
d=pd.DataFrame(rows.values());g=pd.DataFrame(gates)
for tab,name in [(d,'EXPERIMENT_RESULTS'),(g,'GATES'),(pd.DataFrame(intervals),'WEST_EVENT'),(pd.DataFrame(fixed),'FIXED_STATE'),(pd.DataFrame(runtime),'RUNTIME_RESULTS')]:
 tab.to_csv(name+'.csv',index=False)
passed=g[['exposure','noninferior','events','cost','west_interval']].all().all() and g[g.direction=='west'].gain.all()
Path('results.json').write_text(json.dumps(dict(verdict='PASS' if passed else 'FAIL',gates=json.loads(g.to_json(orient='records')),results=json.loads(d.to_json(orient='records')),events={k+'_'+a:[[(int(x)-int(pd.read_csv(dst/(k+'_'+a+'.csv.gz')).stamp.iloc[0]))*1e-9 for x in pair] for pair in v] for (k,a),v in events.items()},ROS1='NOT_RUN',Orin='NOT_RUN'),indent=2)+'\n')
with gzip.open('RECEIPTS.txt.gz','wb') as out:
 for mode in ['fixed','smoke','full']:
  for file in sorted((root/mode).rglob('*')):
   if file.name=='grid.csv':continue
   if file.is_file() and file.name!='zero' and not (mode=='full' and file.name=='frames.csv'):out.write(str(file.relative_to(root)).encode()+b'\n'+file.read_bytes()+b'\n')
print(d['direction arm n ate along rpe events duration updates core_median core_p95 maximum min_support rss_mib process_hz'.split()].round(6).to_string(index=False))
print(g);print(pd.DataFrame(intervals))
fig,axes=plt.subplots(2,3,figsize=(14,7),layout='constrained')
import hashlib
maps=[]
for k,ax in zip(pairs,axes):
 for arm in ['Gate','Cond']:
  old=Path.home()/('m4_open_ws/run/full' if arm in ['H1c','Gate'] else 'm4_deskew_ws/run/full')
  folder=root/'full'/(k+'_'+arm)
  info=pd.read_csv(folder/'stats').iloc[0].to_dict()
  maps.append(dict(direction=k,arm=arm,grid_sha256=hashlib.sha256((folder/'grid.csv').read_bytes()).hexdigest(),**info))
  f=pd.read_csv(dst/(folder.name+'.csv.gz'))
  ax[0].plot(f.elapsed_s,100*f.fine/f.hits,label=arm,lw=.6)
  if arm=='Cond':
   on=f.qualified==1
   ax[0].fill_between(f.elapsed_s.to_numpy(),0,1,where=on.to_numpy(),alpha=.13,transform=ax[0].get_xaxis_transform(),label='Cond qualified')
 assert maps[-1]['grid_sha256']==maps[-2]['grid_sha256']
 ax[0].set_title(k+' / fine hits (%) vs time (s)');ax[0].legend()
 q=d[(d.direction==k)&(d.arm!='A')].set_index('arm')
 for a,names,y in zip(ax[1:],[['ate','along','rpe'],['core_median','core_p95']],['RMSE (m)','Core (ms)']):
  q[names].plot.bar(ax=a,rot=0);a.set_title(k+' / '+y);a.grid(axis='y',alpha=.2)
fig.savefig('scales.png',dpi=125)
pd.DataFrame(maps).to_csv('MAP.csv',index=False)
