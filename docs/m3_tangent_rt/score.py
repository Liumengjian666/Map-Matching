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
 for arm,c in [('A','#747474'),('H0c','#22905b'),('F','#115897'),('Off','#cb5026')]:
  name=k+'_'+arm
  if arm in ['A','H0c']:
   rec=h.loc[(k,arm)].to_dict();rec.update(direction=k,arm=arm)
   f=pd.read_csv(past/(name+'.csv.gz'))
   assert abs(rms(f.error_m)-rec['ate'])<1e-8
  else:
   measure(k,arm,ax)
   rec=rows[k,arm];folder=root/'full'/name
   f=pd.read_csv(dst/(name+'.csv.gz'))
   a=pd.read_csv(folder/'detail.csv')
   desk=pd.read_csv(folder/'desk.csv')
   assert np.array_equal(t,desk.timestamp)
   f=f.join(a).join(desk.drop(columns='timestamp'))
   f.to_csv(dst/(name+'.csv.gz'),index=False,compression={'method':'gzip','mtime':0})
   rec.update(input_mean=f.points.mean(),selected_mean=f.chosen.mean(),tangent_mean=f.tangent.mean(),end_hits_mean=f.hits.mean(),iteration_mean=f['iter'].mean(),no_update=int((f.valid==0).sum()),event_updates=int(f.loc[f.event,'valid'].sum()),peak_error_s=f.elapsed_s.iloc[f.error_m.argmax()])
   for key in ['select_ms','check_ms','lm_ms','terminal_ms','front_ms','chosen','tangent','last_hits']:
    runtime.append(dict(direction=k,arm=arm,subset='all',n=len(t),metric=key,**stats(f[key])))
  assert np.array_equal(t,f.stamp)
  allrows.append(rec)
  for start,end in losses(t,f.error_m.values):spans.append([k,arm,(start-t[0])*1e-9,(end-t[0])*1e-9,(end-start)*1e-9])
  ax[0].plot(f.x,f.y,color=c,label=arm,lw=.9)
  for j,key in enumerate(['error_m','along_m']):
   ax[j+1].plot(f.elapsed_s,f[key],color=c,label=arm,lw=1)
  if arm in ['F','Off']:ax[3].plot(f.elapsed_s,f.hits/f.chosen,label=arm,color=c,lw=.8)
 for j,label in enumerate(['Path (m)','3D error (m)','Along (m)','Endpoint support / ID']):
  a=ax[j];a.set_title(k+' / '+label);a.grid(alpha=.25);a.legend();a.set_xlabel('Time (s)' if j else 'E (m)')
  if j in (1,2):a.set_yscale('symlog',linthresh=.1)
 ax[1].axhline(.5,ls='--',color='black',lw=.6)
 v=rows[k,'F'];a=h.loc[k,'A'];b=h.loc[k,'H0c'];off=rows[k,'Off']
 gates.append(dict(direction=k,accuracy=all(v[q]<=1.05*min(a[q],b[q]) for q in ['ate','rpe']),events=v['events']==0,duration=v['duration']<=a.duration*(.8 if k=='west' else 1),axis=v['along']<=(.90*min(b.along,off['along']) if k=='west' else 1.05*b.along),cost=all(v[q]<=1.2*b[q] for q in ['core_median','core_p95']),along_vs_off=100*(v['along']/off['along']-1),along_vs_H0c=100*(v['along']/b.along-1),median_vs_H0c=100*(v['core_median']/b.core_median-1),p95_vs_H0c=100*(v['core_p95']/b.core_p95-1)))
fig.savefig('tunnels.png',dpi=120)
pd.concat(fixed).to_csv('FIXED.csv',index=False)
pd.DataFrame(runtime).to_csv('RUNTIME_RESULTS.csv',index=False)
pd.DataFrame(spans,columns='direction arm start_s end_s duration_s'.split()).to_csv('EVENTS.csv',index=False)
d=pd.DataFrame(allrows)
d.to_csv('EXPERIMENT_RESULTS.csv',index=False)
g=pd.DataFrame(gates);g.to_csv('GATES.csv',index=False)
passed=g[['accuracy','events','duration','axis']].all().all()
report=dict(verdict='PASS' if passed and g.cost.all() else 'FAIL',performance=bool(passed),cost=bool(g.cost.all()),gates=json.loads(g.to_json(orient='records')),results=json.loads(d.to_json(orient='records')),ROS1='NOT_RUN',Orin='NOT_RUN')
Path('results.json').write_text(json.dumps(report,indent=2)+'\n')
with gzip.open('RECEIPTS.txt.gz','wb') as out:
 for mode in ['fixed','smoke','full']:
  for file in sorted((root/mode).rglob('*')):
   if file.name=='zero' and mode=='full':(dst/(file.parent.name+'_matrices.gz')).write_bytes(gzip.compress(file.read_bytes(),mtime=0));continue
   if file.is_file() and (mode!='full' or file.suffix!='.csv'):out.write(str(file.relative_to(root)).encode()+b'\n'+file.read_bytes()+b'\n')
print(d[['direction','arm','ate','rpe','along','events','duration','updates','core_median','core_p95','rss_mib','process_hz']].round(5).to_string(index=False))
print(g.round(3).to_string(index=False))
