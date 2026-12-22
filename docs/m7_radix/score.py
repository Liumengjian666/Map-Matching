import sys,gzip,hashlib
from pathlib import Path
sys.path.insert(0,str(Path('../m4_rt').resolve()))
src=Path('../m4_rt/evaluate_rt.py').read_text()
exec(src.split(" if arm in ['Geo','Shuffle']")[0]+src[src.index(" f.to_csv"):src.index(" if arm=='A':")])
arms=['Full','H7','H19','H31']
past=pd.read_csv('../m7_early/EXPERIMENT_RESULTS.csv').set_index(['direction','arm'])
fig,axes=plt.subplots(3,2,figsize=(14,10),layout='constrained')
gates=[];eq=[]
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
for j,k in enumerate(pairs):
 ax=axes[:,j]
 m=json.loads((root/k/'contract.json').read_text())
 t,p,r=read_reference(root/m['query']/'lidar_poses.csv','Boreas')
 p-=m['origin']
 ax[0].plot(*p[:,:2].T,'k--',label='Reference')
 for arm in arms:
  name=k+'_'+arm
  measure(k,arm,ax)
  folder=root/'full'/name
  f=pd.read_csv(dst/(name+'.csv.gz'))
  b=pd.read_csv(folder/'desk.csv')
  if arm=='Full':
   b['compensated']=b.raw_count;b['source']=f.points;b['pick_ms']=0
   ref=Path.home()/'m4_deskew_ws/run/full'/(k+'_H0c')
  else:
   ref=Path.home()/'m4_balance_ws/run/full'/name
   assert np.array_equal(b.id_hash,pd.read_csv(ref/'budget.csv').id_hash)
  assert np.array_equal(t,b.timestamp)
  if arm=='Full':assert sha(folder/'zero')==sha(ref/'zero')
  eq.append(dict(direction=k,arm=arm,n=len(f),matrix_sha=sha(folder/'zero'),reference_sha=sha(ref/'zero'),selection_match=len(f) if arm!='Full' else None,updates=f.valid.sum()))
  f=f.join(b.drop(columns=['timestamp','max_xyz','group_ok'],errors='ignore'))
  f.to_csv(dst/(name+'.csv.gz'),index=False,compression={'method':'gzip','mtime':0})
  rec=rows[k,arm]
  rec.update(input_mean=f.source.mean(),selected_mean=f.points.mean(),reduction=1-f.points.sum()/f.source.sum(),
   raw_mean=f.raw_count.mean(),moved_mean=f.compensated.mean(),skipped=1-f.compensated.sum()/f.raw_count.sum(),
   hits_mean=f.hits.mean(),iter_mean=f['iter'].mean(),pick_median=f.pick_ms.median(),front_median=f.front_ms.median(),
   match_median=f.match_ms.median(),e2e_median=f.total_ms.median(),e2e_p95=f.total_ms.quantile(.95))
  for key in ['source','raw_count','compensated','pick_ms','front_ms']:
   runtime.append(dict(direction=k,arm=arm,subset='all',n=len(f),metric=key,**stats(f[key])))
  if arm!='Full':
   for metric in ['time_read_ms','bin_ms','sort_ms','group_ms','move_ms']:
    runtime.append(dict(direction=k,arm=arm,subset='all',n=len(f),metric=metric,**stats(f[metric])))
    rec[metric]=f[metric].median()
   base=rows[k,'Full'];prev=past.loc[k,arm]
   ref85=pd.read_csv('../m7_early/archive/'+name+'.csv.gz')
   assert np.array_equal(f.id_hash,ref85.id_hash)
   rec['post_delta_max']=np.linalg.norm(f[['x','y','z']].values-ref85[['x','y','z']].values,axis=1).max()
   gates.append(dict(direction=k,arm=arm,prior_accuracy=all(rec[q]<=1.05*prev[q] for q in ['ate','along','rpe']),
    **{q+'_vs85_pct':100*(rec[q]/prev[q]-1) for q in ['ate','along','rpe','core_median']},accuracy=all(rec[q]<=1.05*base[q] for q in ['ate','along','rpe']),
    events=rec['events']==0,points=rec['reduction']>=.50,median=rec['core_median']<=.7*base['core_median'],
    p95=rec['core_p95']<=1.05*base['core_p95'],history_median=prev.core_median,
    **{q+'_pct':100*(rec[q]/base[q]-1) for q in ['ate','along','rpe','core_median','core_p95','front_median','match_median']}))
  ax[0].plot(f.x,f.y,label=arm,alpha=.85)
  for a,key in zip(ax[1:],['error_m','along_m']):a.plot(f.elapsed_s,f[key],label=arm,alpha=.8,lw=.75)
 for i,label in enumerate(['Path (m)','3D error (m)','Along (m)']):
  ax[i].set_title(k+' / '+label);ax[i].grid(alpha=.25);ax[i].legend();ax[i].set_xlabel('Time (s)' if i else 'Easting (m)')
 ax[1].axhline(.5,color='black',ls='--',lw=.7)
fig.savefig('tunnels.png',dpi=125)
d=pd.DataFrame(rows.values());g=pd.DataFrame(gates)
for table,file in [(d,'EXPERIMENT_RESULTS'),(g,'GATES'),(pd.DataFrame(runtime),'RUNTIME_RESULTS'),(pd.DataFrame(eq),'IDENTITY')]:
 table.to_csv(file+'.csv',index=False)
passed=g[['prior_accuracy','accuracy','events','points','median','p95']].all().all()
report=dict(verdict='PASS' if passed else 'FAIL',same_selection=True,bitwise_equivalence_required=False,gates=json.loads(g.to_json(orient='records')),results=json.loads(d.to_json(orient='records')),ROS1='NOT_RUN',Orin='NOT_RUN')
Path('results.json').write_text(json.dumps(report,indent=2)+'\n')
fig,axes=plt.subplots(2,3,figsize=(14,7),layout='constrained')
for ax,k in zip(axes,pairs):
 x=d[d.direction==k].set_index('arm').loc[arms]
 for a,keys,title in zip(ax,[['raw_mean','moved_mean','selected_mean'],['front_median','match_median','core_median','core_p95'],['ate','along','rpe']],['Points','Time (ms)','RMSE (m)']):
  x[keys].plot.bar(ax=a,rot=0,fontsize=9)
  a.set_title(k+' / '+title);a.legend(fontsize=7);a.grid(axis='y',alpha=.23);a.set_xlabel('')
 ax[1].axhline(.7*x.loc['Full','core_median'],ls='--',color='black')
fig.savefig('cost.png',dpi=125)
with gzip.open('RECEIPTS.txt.gz','wb') as out:
 for mode in ['fixed','smoke','full']:
  for file in sorted((root/mode).rglob('*')):
   if file.name=='zero' and mode=='full':
    (dst/(file.parent.name+'_matrices.gz')).write_bytes(gzip.compress(file.read_bytes(),mtime=0));continue
   if file.is_file() and (mode!='full' or file.suffix!='.csv'):out.write(str(file.relative_to(root)).encode()+b'\n'+file.read_bytes()+b'\n')
print(d[['direction','arm','ate','rpe','along','maximum','events','core_median','core_p95','front_median','match_median','pick_median','skipped','rss_mib','process_hz']].round(5).to_string(index=False))
print(g.round(3).to_string(index=False))
fig,axs=plt.subplots(1,2,figsize=(11,4),layout='constrained')
profiles=[]
for k,ax in zip(pairs,axs):
 for tag,path in [('comparison',k+'-profile.csv'),('radix',k+'_H7_smoke.csv')]:
  f=pd.read_csv(path)
  for field in ['bin_ms','sort_ms','group_ms','pick_ms','move_ms']:
   profiles.append(dict(direction=k,arm=tag,metric=field,n=len(f),**stats(f[field])))
 tab=pd.DataFrame(profiles)
 tab[tab.direction==k].pivot(index='metric',columns='arm',values='median').plot.bar(ax=ax,rot=0)
 ax.set_title(k+' / 20 frames, median (ms)');ax.set_xlabel('')
tab.to_csv('PROFILE.csv',index=False)
fig.savefig('profile.png',dpi=120)
