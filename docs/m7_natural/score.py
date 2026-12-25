from pathlib import Path
import sys, gzip, hashlib
sys.path.insert(0,str(Path('../m4_rt').resolve()))
src=Path('../m4_rt/evaluate_rt.py').read_text()
exec(src[:src.index(" if arm in ['Geo','Shuffle']")]+src[src.index(" f.to_csv"):src.index(" if arm=='A':")])
base=pd.read_csv('../m7_radix/EXPERIMENT_RESULTS.csv').set_index(['direction','arm'])
fig,axes=plt.subplots(3,2,figsize=(14,10),layout='constrained')
fig2,axs=plt.subplots(1,2,figsize=(12,4),layout='constrained')
gates=[]; segment=[]; shapes=[]; tab=[]
def summary(a,f):
 return dict(arm=a,n=len(f),along=rms(f.along_m.to_numpy()),ate=rms(f.error_m.to_numpy()),max_error=f.error_m.max(),updates=int(f.valid.sum()))
def draw(ax,a,f):
 ax[0].plot(f.x,f.y,label=a,lw=1)
 ax[1].plot(f.elapsed_s,f.error_m,label=a,lw=.8)
 ax[2].plot(f.elapsed_s,f.along_m,label=a,lw=.8)
for j,k in enumerate(['east','west']):
 ax=axes[:,j]
 ref=pd.read_csv('../m7_radix/archive/'+k+'_Full.csv.gz')
 v=base.loc[k,'Full']
 assert v.events==0 and abs(rms(ref.error_m.values)-v.ate)<1e-10
 m=json.loads((root/k/'contract.json').read_text())
 t,p,_=read_reference(root/m['query']/'lidar_poses.csv','Boreas')
 p-=m['origin']
 ax[0].plot(*p[:,:2].T,'k--',label='Reference')
 draw(ax,'Full',ref)
 if k=='west':
  a=pd.read_csv('../m4_deskew/archive/west_A.csv.gz')
  mask=a.event.to_numpy(bool)
  assert sum(mask)==209 and np.array_equal(a.stamp,t)
  for name,sub in [('A',a),('Full',ref)]:
   segment.append(summary(name,sub[mask]))
   axs[0].plot(sub.elapsed_s[mask],sub.along_m[mask],label=name)
   if name!='A':axs[1].plot(sub.elapsed_s[mask],sub.along_m[mask],label=name)
  seg=segment[-1]['along']
 for arm in ['U7','U19','U31']:
  name=k+'_'+arm;folder=root/'full'/name
  measure(k,arm,ax)
  f=pd.read_csv(dst/(name+'.csv.gz'));b=pd.read_csv(folder/'desk.csv')
  h=pd.read_csv('../m4_budget/archive/'+k+'_H'+arm[1:]+'.csv.gz')
  assert np.array_equal(t,f.stamp) and np.array_equal(t,ref.stamp) and np.array_equal(t,b.timestamp)
  assert np.array_equal(b.source,ref.points) and np.array_equal(b.id_hash,h.id_hash)
  assert np.array_equal(f.points,ref.points//2)
  f=f.join(b.drop(columns=['timestamp','max_xyz','group_ok']))
  f.to_csv(dst/(name+'.csv.gz'),index=False,compression={'method':'gzip','mtime':0})
  draw(ax,arm,f)
  z=rows[k,arm]
  z.update(input_mean=f.source.mean(),selected_mean=f.points.mean(),reduction=1-f.points.sum()/f.source.sum(),hits_mean=f.hits.mean(),iter_mean=f['iter'].mean(),pick_median=f.pick_ms.median(),front_median=f.front_ms.median(),match_median=f.match_ms.median(),e2e_median=f.total_ms.median(),e2e_p95=f.total_ms.quantile(.95),same_id=len(f),legacy_along=rms(h.along_m.values),legacy_max_post_diff=np.linalg.norm((f[['x','y','z']]-h[['x','y','z']]).values,axis=1).max())
  for key in ['time_read_ms','bin_ms','sort_ms','group_ms','move_ms','pick_ms','front_ms','compensated','source','raw_count']:
   runtime.append(dict(direction=k,arm=arm,subset='all',n=len(f),metric=key,**stats(f[key])))
  delta={q+'_pct':100*(z[q]/v[q]-1) for q in ['ate','along','rpe','core_median','core_p95']}
  if k=='west':
   segment.append(summary(arm,f[mask]))
   delta['segment_pct']=100*(segment[-1]['along']/seg-1)
   for panel in axs:panel.plot(f.elapsed_s[mask],f.along_m[mask],label=arm)
  gates.append(dict(direction=k,arm=arm,points=z['reduction']>=.5,accuracy=all(delta[q+'_pct']<=5 for q in ['ate','along','rpe']),critical=delta.get('segment_pct',0)<=5,no_events=z['events']==0 and z['duration']==0,cost=delta['core_median_pct']<=-30 and delta['core_p95_pct']<=5,**delta))
 for x,s in zip(ax,['Horizontal trajectory (m)','3D error (m)','Along-track error (m)']):
  x.set_title(k+' / '+s);x.grid(alpha=.25);x.legend();x.set_xlabel('Easting (m)' if x==ax[0] else 'Time (s)')
 for arm in ['Full','H7','H19','H31','U7','U19','U31']:
  r=rows[k,arm] if arm.startswith('U') else base.loc[k,arm]
  tab.append(dict(direction=k,arm=arm,historical=not arm.startswith('U'),**{q:r[q] for q in ['ate','along','rpe','core_median','core_p95','rss_mib','process_hz']}))
for x,title in zip(axs,['Native A and normalized H0c','Full and half-budget H0c']):
 x.set_title(title+' / west');x.set_xlabel('Time (s)');x.set_ylabel('Signed along-track error (m)');x.grid(alpha=.3);x.legend()
fig2.savefig('west.png',dpi=135);fig.savefig('trajectories.png',dpi=125)
d=pd.DataFrame(rows.values());g=pd.DataFrame(gates);c=pd.DataFrame(tab)
for data,file in [(d,'EXPERIMENT_RESULTS'),(g,'GATES'),(c,'COMPARISON'),(pd.DataFrame(runtime),'RUNTIME_RESULTS'),(pd.DataFrame(segment),'WEST_EVENT')]:data.to_csv(file+'.csv',index=False)
fig,panels=plt.subplots(2,2,figsize=(12,7),layout='constrained')
for k,ps in zip(['east','west'],panels):
 for ax,keys,title in zip(ps,[['ate','along','rpe'],['core_median','core_p95']],['RMSE (m)','Core time (ms)']):
  c[c.direction==k].set_index('arm')[keys].plot.bar(ax=ax,rot=0)
  ax.set_title(k+' / '+title);ax.set_xlabel('Full and H historical, U current')
fig.savefig('cost.png',dpi=125)
passed=bool(g[['points','accuracy','critical','no_events','cost']].all().all())
Path('results.json').write_text(json.dumps(dict(screen='PASS' if passed else 'FAIL',timing='historical comparison only',ROS1='NOT_RUN',Orin='NOT_RUN',gates=json.loads(g.to_json(orient='records')),results=json.loads(d.to_json(orient='records')),west=segment),indent=2)+'\n')
with gzip.open('RECEIPTS.txt.gz','wb') as out:
 for mode in ['fixed','smoke','full']:
  for file in sorted((root/mode).rglob('*')):
   if file.name=='zero' and mode=='full':
    (dst/(file.parent.name+'_matrices.gz')).write_bytes(gzip.compress(file.read_bytes(),mtime=0));continue
   if file.is_file() and (mode!='full' or file.suffix!='.csv'):out.write(str(file.relative_to(root)).encode()+b'\n'+file.read_bytes()+b'\n')
