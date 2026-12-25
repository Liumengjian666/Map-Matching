import sys,gzip,hashlib
from pathlib import Path
sys.path.insert(0,str(Path.home()/'m4_swap_ws/run'))
src=Path('../m4_rt/evaluate_rt.py').read_text()
exec(src.split(" if arm in ['Geo','Shuffle']")[0]+src[src.index(" f.to_csv"):src.index(" if arm=='A':")])
arms=['Full','U7','H7','U19','H19','U31','H31']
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
   ref=Path.home()/'m4_swap_ws/run/full'/(k+'_H0c')
  else:
   ref=folder
   assert np.array_equal(b.source,pd.read_csv(root/'full'/(k+'_Full')/'frames.csv').points)
   assert np.array_equal(f.points,b.source//2)
   assert np.array_equal(b.id_hash[:20],pd.read_csv(root/'smoke'/name/'desk.csv').id_hash)
  assert np.array_equal(t,b.timestamp)
  if arm=='Full':assert sha(folder/'zero')==sha(ref/'zero')
  eq.append(dict(direction=k,arm=arm,n=len(f),matrix_sha=sha(folder/'zero'),reference_sha=sha(ref/'zero') if arm=='Full' else None,selection_prefix=20 if arm!='Full' else None,updates=f.valid.sum()))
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
   base=rows[k,'Full']
   for other in (['Full','U'+arm[1:]] if arm[0]=='H' else ['Full']):
    v=rows[k,other]
    assert v['events']==0 or other!='Full'
    delta={q+'_pct':100*(rec[q]/v[q]-1) for q in ['ate','along','rpe','core_median','core_p95','front_median','match_median']}
    ok=all(rec[q]<=1.05*v[q] for q in ['ate','along','rpe']) and rec['events']==0 and rec['reduction']>=.5
    cost=rec['core_median']<=.7*v['core_median'] and rec['core_p95']<=1.05*v['core_p95']
    gates.append(dict(direction=k,arm=arm,vs=other,accuracy=ok,engineering=ok and (cost or other!='Full'),advantage=other!='Full' and rec['along']<=.90*v['along'] and rec['core_median']<=1.05*v['core_median'],**delta))
  ax[0].plot(f.x,f.y,label=arm,alpha=.85)
  for a,key in zip(ax[1:],['error_m','along_m']):a.plot(f.elapsed_s,f[key],label=arm,alpha=.8,lw=.75)
 for i,label in enumerate(['Path (m)','3D error (m)','Along (m)']):
  ax[i].set_title(k+' / '+label);ax[i].grid(alpha=.25);ax[i].legend();ax[i].set_xlabel('Time (s)' if i else 'Easting (m)')
 ax[1].axhline(.5,color='black',ls='--',lw=.7)
fig.savefig('tunnels.png',dpi=125)
d=pd.DataFrame(rows.values());g=pd.DataFrame(gates)
for table,file in [(d,'EXPERIMENT_RESULTS'),(g,'GATES'),(pd.DataFrame(runtime),'RUNTIME_RESULTS'),(pd.DataFrame(eq),'IDENTITY')]:
 table.to_csv(file+'.csv',index=False)
h=g[g.arm.str.startswith('H')]
passed=bool(h.engineering.all())
adv=bool((h.groupby('direction').advantage.sum()>=2).all())
report=dict(verdict='PASS' if passed and adv else 'FAIL',engineering=passed,additional_target=adv,full_matrix_verified=True,gates=json.loads(g.to_json(orient='records')),results=json.loads(d.to_json(orient='records')),ROS1='NOT_RUN',Orin='NOT_RUN')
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
