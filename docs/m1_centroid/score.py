import sys,gzip,hashlib
from pathlib import Path
sys.path.insert(0,str(Path('../m4_rt').resolve()))
src=Path('../m4_rt/evaluate_rt.py').read_text()
exec(src.split(" if arm in ['Geo','Shuffle']")[0]+src[src.index(" f.to_csv"):src.index(" if arm=='A':")])
import tarfile
old=pd.concat([pd.read_csv('../m7_radix/EXPERIMENT_RESULTS.csv'),pd.read_csv('UNIFORM95.csv')],ignore_index=True)
ref=old.set_index(['direction','arm'])
fig,ax=plt.subplots(3,2,figsize=(14,10),layout='constrained')
fixed=[];gates=[];intervals=[]
for j,k in enumerate(pairs):
 base=ref.loc[k,'Full']
 full=pd.read_csv('../m7_radix/archive/'+k+'_Full.csv.gz')
 ax[0,j].plot(full.x,full.y,label='Full',color='black')
 for i,key in enumerate(['error_m','along_m'],1):ax[i,j].plot(full.elapsed_s,full[key],label='Full',color='black')
 for seed in ['7','19','31']:
  arm='P'+seed;name=k+'_'+arm;d=root/'full'/name
  measure(k,arm,ax[:,j])
  f=pd.read_csv(dst/(name+'.csv.gz'))
  b=pd.read_csv(d/'desk.csv')
  assert np.array_equal(f.stamp,b.timestamp) and np.array_equal(f.stamp,full.stamp)
  assert np.array_equal(f.points,b.source//2) and np.array_equal(b.source,full.points)
  r=rows[k,arm]
  r.update(input_mean=b.source.mean(),selected_mean=f.points.mean(),reduction=1-f.points.sum()/b.source.sum(),hits_mean=f.hits.mean(),iter_mean=f['iter'].mean(),front_median=b.front_ms.median(),pick_median=b.pick_ms.median(),match_median=f.match_ms.median(),e2e_median=f.total_ms.median(),e2e_p95=f.total_ms.quantile(.95),updates_missed=len(f)-r['updates'])
  for key in ['source','raw_count','compensated','pick_ms','front_ms','time_read_ms','bin_ms','sort_ms','group_ms','move_ms']:
   runtime.append(dict(direction=k,arm=arm,subset='all',n=len(f),metric=key,**stats(b[key])))
  (dst/(name+'_matrices.gz')).write_bytes(gzip.compress((d/'zero').read_bytes(),mtime=0))
  (dst/(name+'_front.gz')).write_bytes(gzip.compress((d/'desk.csv').read_bytes(),mtime=0))
  delta={q:r[q]/base[q]-1 for q in ['ate','along','rpe','core_median','core_p95']}
  ratios={a:r['core_median']/ref.loc[(k,a+seed),'core_median']-1 for a in 'HU'}
  gates.append(dict(direction=k,arm=arm,**delta,**ratios,accuracy=max(delta[q] for q in ['ate','along','rpe'])<=.05,events_ok=r['events']==0 and r['duration']==0,cost=delta['core_median']<=-.30 and delta['core_p95']<=.05,half=r['reduction']>=.5))
  for line in (root/'fixed'/(name+'.log')).read_text().splitlines():
   if line.startswith('CENTROID '):
    _,idx,n,h,p,hh,ph=line.split()
    fixed.append(dict(direction=k,arm=arm,frame=int(idx),cells=int(n),H_sse=float(h),P_sse=float(p),H_hash=hh,P_hash=ph))
  ax[0,j].plot(f.x,f.y,label=arm)
  for i,key in enumerate(['error_m','along_m'],1):ax[i,j].plot(f.elapsed_s,f[key],label=arm,alpha=.75)
  if k=='west':
   m=f.elapsed_s.between(88.666,110.286)
   for a,v in [('Full',full),(arm,f)]:
    if a=='Full' and seed!='7':continue
    intervals.append(dict(arm=a,n=int(m.sum()),along=rms(v.along_m[m]),ate=rms(v.error_m[m]),peak=v.error_m[m].max()))
 for i,title in enumerate(['Track (m)','3D error (m)','Along error (m)']):
  ax[i,j].set_title(k+' / '+title);ax[i,j].legend();ax[i,j].grid(alpha=.25)
  if i:ax[i,j].set_xlabel('Elapsed time (s)')
fig.savefig('tracks.png',dpi=110)
d=pd.DataFrame(rows.values());g=pd.DataFrame(gates);v=pd.DataFrame(fixed)
assert len(v)==18 and d.n.sum()==12480
v['H_rms']=np.sqrt(v.H_sse/v.cells);v['P_rms']=np.sqrt(v.P_sse/v.cells)
for a in 'HP':
 print(a,np.sqrt(v[a+'_sse'].sum()/v.cells.sum()))
gain=1-np.sqrt(v.P_sse.sum()/v.H_sse.sum())
worst=dict(P=max(0.,g.along.max()))
for a in 'HU':
 worst[a]=max([0.]+[ref.loc[(k,a+s),'along']/ref.loc[(k,'Full'),'along']-1 for k in pairs for s in ('7','19','31')])
qualified=bool(g[['accuracy','events_ok','cost','half']].all().all())
competition={a:bool(worst[a]>0 and worst['P']<=.8*worst[a] and g[a].max()<=.05) for a in 'HU'}
outcome=dict(verdict='PASS' if qualified and gain>=.2 and all(competition.values()) else 'FAIL',main=qualified,mechanism=bool(gain>=.2),centroid_gain=gain,worst_excess=worst,competition=competition,events={k+'_'+a:[[int(i),int(j)] for i,j in ev] for (k,a),ev in events.items()},ROS1='NOT_RUN',Orin='NOT_RUN')
print(outcome)
print(g.round(5).to_string(index=False))
allrows=pd.concat([old,d],ignore_index=True)
for name,frame in [('EXPERIMENT_RESULTS',d),('COMPARISON',allrows),('GATES',g),('FIXED_STATE',v),('WEST_EVENT',pd.DataFrame(intervals)),('RUNTIME_RESULTS',pd.DataFrame(runtime))]:frame.to_csv(name+'.csv',index=False)
Path('results.json').write_text(json.dumps(outcome,indent=2)+'\n')
fig,ax=plt.subplots(1,3,figsize=(14,4),layout='constrained')
ax[0].plot(v.H_rms*100,'o-',label='Stratified');ax[0].plot(v.P_rms*100,'s-',label='Paired')
ax[0].set_title('Centroid RMS (cm), frame x seed')
for j,k in enumerate(pairs,1):
 for a,label in [('F','Full'),('H','Stratified'),('U','Uniform'),('P','Paired')]:
  x=allrows[(allrows.direction==k)&allrows.arm.str.startswith(a)]
  ax[j].scatter(x.core_median,x.along*100,label=label)
  for r in x.itertuples():ax[j].annotate(r.arm,(r.core_median,r.along*100),fontsize=8)
 ax[j].set_title(k+' / along RMS (cm)');ax[j].set_xlabel('Core median (ms)');ax[j].margins(.15)
for a in ax:a.grid(alpha=.2);a.legend(fontsize=7)
fig.savefig('comparison.png',dpi=130)
with tarfile.open('RECEIPTS.tar.gz','w:gz') as out:
 for mode in ['fixed','smoke','full']:
  for p in (root/mode).rglob('*'):
   if p.is_file() and (mode!='full' or p.name not in ['frames.csv','zero','desk.csv']):out.add(p,arcname=str(p.relative_to(root)))
