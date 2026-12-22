import sys,gzip
from pathlib import Path
old=Path.home()/'m4_deskew_ws'
sys.path.insert(0,str(old/'docs/m4_rt'))
src=(old/'docs/m4_rt/evaluate_rt.py').read_text()
exec(src.split(" if arm in ['Geo','Shuffle']")[0]+src[src.index(" f.to_csv"):src.index(" if arm=='A':")])
past=old/'docs/m4_deskew/archive'
h=pd.read_csv(past/'RESULTS.csv').set_index(['direction','arm'])
fig,axes=plt.subplots(4,2,figsize=(14,12),layout='constrained')
allrows=[];fixed=[];gates=[];spans=[]
for i,k in enumerate(pairs):
 ax=axes[:,i]
 m=json.loads((root/k/'contract.json').read_text())
 t,p,r=read_reference(root/m['query']/'lidar_poses.csv','Boreas')
 p-=m['origin']
 u=pd.read_csv(k+'_fixed.csv')
 u['direction']=k
 delta=u[['tx','ty','tz']].values-p[u.frame]
 u['err_m']=np.linalg.norm(delta,axis=1);u['axis_m']=delta@m['axis']
 fixed.append(u)
 ax[0].plot(*p[:,:2].T,'k--',label='Reference')
 for arm,c in [('A','#888888'),('Off','#8080c0'),('Full','#15906a'),('ID','#1264a1'),('Random','#c0501f')]:
  name=k+'_'+arm
  if arm=='A':
   rec=h.loc[(k,arm)].to_dict();rec.update(direction=k,arm=arm)
   rows[k,arm]=rec
   f=pd.read_csv(past/(name+'.csv.gz'))
   assert abs(rms(f.error_m)-rec['ate'])<1e-8
  elif arm=='Off':
   src=Path('../m3_tangent_rt')
   rec=pd.read_csv(src/'EXPERIMENT_RESULTS.csv').set_index(['direction','arm']).loc[k,arm].to_dict()
   rec.update(direction=k,arm=arm)
   f=pd.read_csv(src/'archive'/(name+'.csv.gz'))
   assert abs(rec['ate']-rms(f.error_m))<1e-8
   rows[k,arm]=rec
  else:
   measure(k,arm,ax)
   rec=rows[k,arm];folder=root/'full'/name
   f=pd.read_csv(dst/(name+'.csv.gz'))
   a=pd.read_csv(folder/'detail.csv')
   desk=pd.read_csv(folder/'desk.csv')
   assert np.array_equal(t,desk.timestamp)
   f=f.join(a).join(desk.drop(columns='timestamp'))
   f.to_csv(dst/(name+'.csv.gz'),index=False,compression={'method':'gzip','mtime':0})

   rec.update(input_mean=f.points.mean(),selected_mean=f.chosen.mean(),anchor_mean=f.anchors.mean(),
              extra_mean=(f.chosen-f.anchors).mean(),hits_mean=f.hits.mean(),iters=f['iter'].mean(),
              reduction=1-f.chosen.sum()/f.points.sum(),optimistic_ms=(f.core_ms-f.budget_ms).median(),
              select_median=f.select_ms.median(),budget_median=f.budget_ms.median(),solver_median=f.solver_ms.median())
   for key in ['budget_ms','random_ms','copy_ms','select_ms','solver_ms','chosen','anchors','front_ms']:
    runtime.append(dict(direction=k,arm=arm,subset='all',n=len(t),metric=key,**stats(f[key])))
  assert np.array_equal(t,f.stamp)
  allrows.append(rec)
  for start,end in losses(t,f.error_m.values):spans.append([k,arm,(start-t[0])*1e-9,(end-t[0])*1e-9,(end-start)*1e-9])
  ax[0].plot(f.x,f.y,color=c,label=arm,lw=.9)
  for j,key in enumerate(['error_m','along_m']):
   ax[j+1].plot(f.elapsed_s,f[key],color=c,label=arm,lw=1)
  if arm in ['Full','ID','Random']:ax[3].plot(f.elapsed_s,f.hits/f.chosen,label=arm,color=c,lw=.8)
 for j,label in enumerate(['Path (m)','3D error (m)','Along (m)','Endpoint support / selected']):
  a=ax[j];a.set_title(k+' / '+label);a.grid(alpha=.25);a.legend();a.set_xlabel('Time (s)' if j else 'E (m)')
  if j in (1,2):a.set_yscale('symlog',linthresh=.1)
 ax[1].axhline(.5,ls='--',color='black',lw=.6)

 full=rows[k,'Full'];rnd=rows[k,'Random'];v=rows[k,'ID']
 for arm in ['ID','Random']:
  x=rows[k,arm]
  gates.append(dict(direction=k,arm=arm,points=x['reduction']>=.50,accuracy=all(x[q]<=1.05*full[q] for q in ['ate','rpe','along']),events=x['events']==0,
   cost=x['core_median']<=.7*full['core_median'] and x['core_p95']<=1.05*full['core_p95'],
   guidance=arm=='ID' and x['events']<=rnd['events'] and all(x[q]<=rnd[q]*(.9 if q=='along' and k=='west' else 1.05) for q in ['ate','rpe','along']),
   **{q+'_vs_'+tag:100*(x[q]/rows[k,tag][q]-1) for tag in ['Full','Random'] for q in ['ate','rpe','along','core_median','core_p95']}))
fig.savefig('tunnels.png',dpi=120)
pd.concat(fixed).to_csv('FIXED.csv',index=False)
pd.DataFrame(runtime).to_csv('RUNTIME_RESULTS.csv',index=False)
pd.DataFrame(spans,columns='direction arm start_s end_s duration_s'.split()).to_csv('EVENTS.csv',index=False)
d=pd.DataFrame(allrows)
d.to_csv('EXPERIMENT_RESULTS.csv',index=False)
g=pd.DataFrame(gates);g.to_csv('GATES.csv',index=False)

v=g[g.arm=='ID']
passed=v[['accuracy','events','points','guidance']].all().all()
report=dict(verdict='PASS' if passed and v.cost.all() else 'FAIL',performance=bool(passed),cost=bool(v.cost.all()),gates=json.loads(g.to_json(orient='records')),results=json.loads(d.to_json(orient='records')),ROS1='NOT_RUN',Orin='NOT_RUN')
Path('results.json').write_text(json.dumps(report,indent=2)+'\n')
with gzip.open('RECEIPTS.txt.gz','wb') as out:
 for mode in ['fixed','smoke','full']:
  for file in sorted((root/mode).rglob('*')):
   if file.name=='zero' and mode=='full':(dst/(file.parent.name+'_matrices.gz')).write_bytes(gzip.compress(file.read_bytes(),mtime=0));continue
   if file.is_file() and (mode!='full' or file.suffix!='.csv'):out.write(str(file.relative_to(root)).encode()+b'\n'+file.read_bytes()+b'\n')
print(d[['direction','arm','ate','rpe','along','events','duration','updates','core_median','core_p95','rss_mib','process_hz']].round(5).to_string(index=False))
print(g.round(3).to_string(index=False))
fig,axes=plt.subplots(2,3,figsize=(12,6),layout='constrained')
for ax,k in zip(axes,pairs):
 arms=['Full','ID','Random']
 data=d[d.direction==k].set_index('arm').loc[arms]
 for a,cols,title in zip(ax,[['input_mean','selected_mean','hits_mean'],['ate','along','rpe'],['core_median','core_p95','select_median','solver_median']],['Points','RMSE (m)','Time (ms)']):
  data[cols].plot.bar(ax=a,rot=0,fontsize=9)
  a.set_title(k+' / '+title);a.legend(fontsize=7);a.grid(axis='y',alpha=.23);a.set_xlabel('')
fig.savefig('budget.png',dpi=125)
