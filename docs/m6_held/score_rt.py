from pathlib import Path
import sys,gzip
old=Path('/home/jian/m4_deskew_ws')
sys.path.insert(0,str(old/'docs/m4_rt'))
source=(old/'docs/m4_rt/evaluate_rt.py').read_text()
# Use the identical reference, RPE and event calculation, without the old selection controls.
exec(source.split(" if arm in ['Geo','Shuffle']")[0]+source[source.index(" f.to_csv"):source.index(" if arm=='A':")])
past=old/'docs/m4_deskew/archive'
historical=pd.read_csv(past/'RESULTS.csv',float_precision='round_trip').set_index(['direction','arm'])
fig,axes=plt.subplots(4,2,figsize=(14,11),layout='constrained')
choices=[];series=[];gates=[];spans=[]
for col,k in enumerate(pairs):
 ax=axes[:,col]
 m=json.loads((root/k/'contract.json').read_text())
 t,p,r=read_reference(root/m['query']/'lidar_poses.csv','Boreas')
 p-=m['origin']
 ax[0].plot(*p[:,:2].T,'k--',label='Ref')
 for arm,c in [('A','#a33b12')]:
  measure(k,arm,ax)
  folder=root/'full'/(k+'_'+arm)
  f=pd.read_csv(dst/(folder.name+'.csv.gz'),float_precision='round_trip')
  h=pd.read_csv(past/(folder.name+'.csv.gz'),float_precision='round_trip')
  z=pd.read_csv(folder/'seed.csv',float_precision='round_trip')
  desk=pd.read_csv(folder/'desk.csv')
  assert np.array_equal(t,h.stamp) and np.array_equal(t,desk.timestamp)
  assert np.array_equal(f.points,h.points)
  ix=z.guided.astype(bool)
  a=rows[k,arm]
  b=historical.loc[(k,arm)]
  pre=losses(t,h.error_m.values)
  assert len(pre)==b.events and abs(rms(h.error_m)-b.ate)<1e-9
  new=events[k,arm]
  for v,name in [(pre,'base'),(new,'guided')]:
   for start,end in v:spans.append([k,arm,name,(start-t[0])*1e-9,(end-t[0])*1e-9,(end-start)*1e-9])
  no_added=len(new)<=len(pre) and all(any(x<=l and y>=j for x,y in pre) for j,l in new)
  acc=a['ate']<=b.ate*1.05 and a['rpe']<=b.rpe*1.05
  cost=a['core_median']<=1.2*b.core_median and a['core_p95']<=1.2*b.core_p95
  primary=k=='west' and arm=='A'
  duration=a['duration']<=b.duration*(.8 if primary else 1)
  first=int(t[ix.values][0]) if ix.any() else None
  opportunity=not primary or (first is not None and first<pre[0][1])
  gates.append(dict(direction=k,arm=arm,accuracy=bool(acc),cost=bool(cost),duration=bool(duration),no_new=bool(no_added),opportunity=bool(opportunity),ate_delta_pct=100*(a['ate']/b.ate-1),rpe_delta_pct=100*(a['rpe']/b.rpe-1),core_delta_pct=100*(a['core_median']/b.core_median-1),p95_delta_pct=100*(a['core_p95']/b.core_p95-1)))
  coords=['px','py','pz','mx','my','mz','x','y','z','qx','qy','qz','qw']
  same=(f[coords].values==h[coords].values).all(axis=1)
  f=f.join(z).join(pd.read_csv(folder/'validation.csv')).join(desk.drop(columns='timestamp'))
  f['historical_error']=h.error_m
  f['historical_event']=h.event
  f['prediction_error']=np.linalg.norm(f[['px','py','pz']].values-p,axis=1)
  f['seed_error']=np.linalg.norm(f[['tx','ty','tz']].values-p,axis=1)
  f['match_error']=np.linalg.norm(f[['mx','my','mz']].values-p,axis=1)
  f['shift']=np.hypot(f.dx,f.dy)
  f['same_pose']=same
  f['direction']=k;f['arm']=arm
  f.to_csv(dst/(folder.name+'.csv.gz'),index=False,compression={'method':'gzip','mtime':0})
  choices.append(f[f.proposed==1])
  for label,mask in [('all',np.ones(len(t),bool)),('trigger',ix),('original_event',h.event),('outside_original',~h.event)]:
   u=f[mask]
   if not len(u):continue
   for key in ['probe_ms','verify_ms','front_ms','shift','prediction_error','match_error','seed_error','core_ms']:
    runtime.append(dict(direction=k,arm=arm,subset='seed_'+label,n=len(u),metric=key,**stats(u[key])))
  tiles,size=map(int,(folder/'tiles').read_text().split())
  a.update(proposed=int(f.proposed.sum()),guided=int(ix.sum()),identical=int(same.sum()),tiles=tiles,payload_MiB=size/2**20,first_s=(first-int(t[0]))*1e-9 if first is not None else None)
  series.extend([dict(b,direction=k,arm=arm,kind='historical'),dict(a,kind='guided')])
  ax[0].plot(f.x,f.y,label=arm,color=c,alpha=.8)
  for line in [1,2]:
   key='error_m' if line==1 else 'along_m'
   ax[line].plot(f.elapsed_s,f[key],label=arm,color=c)
   ax[line].plot(h.elapsed_s,h[key],label=arm+' original',color=c,ls=':',alpha=.8)
   ax[line].scatter(f.elapsed_s[ix],f[key][ix],color=c,marker='x',s=25)
  ax[3].plot(f.elapsed_s,f['shift'],color=c,label=arm,ls='-' if arm=='A' else '--')
  for lo,hi in pre:
   for i in range(1,4):ax[i].axvspan((lo-t[0])*1e-9,(hi-t[0])*1e-9,alpha=.1,color=c)
 for i,label in enumerate(['Trajectory (m)','3D error (m)','Along tunnel (m)','Seed displacement (m)']):
  a=ax[i];a.set_title(k+'   /   '+label);a.grid(alpha=.25);a.legend(fontsize=8);a.set_xlabel('E (m)' if not i else 'Time (s)')
 ax[1].axhline(.5,c='black',lw=.7);ax[1].set_yscale('symlog',linthresh=.5)
fig.savefig(dst/'tunnels.png',dpi=130)
pd.DataFrame(series).to_csv('RT_EXPERIMENT_RESULTS.csv',index=False)
pd.DataFrame(runtime).to_csv('RT_RUNTIME_RESULTS.csv',index=False)
pd.DataFrame(spans,columns=['direction','arm','variant','start','end','duration']).to_csv('INTERVALS.csv',index=False)
pd.concat(choices).to_csv('TRIGGERS.csv',index=False)
pd.DataFrame(gates).to_csv('GATES.csv',index=False)
passed=all(g[k] for g in gates for k in ['accuracy','cost','duration','no_new','opportunity'])
report=dict(corridor=json.loads(Path('corridor.json').read_text()),verdict='PASS' if passed else 'FAIL',gates=gates,results=list(rows.values()),ROS1='NOT_RUN',Orin='NOT_RUN')
Path('results.json').write_text(json.dumps(report,indent=2,default=lambda x:x.item(),allow_nan=False)+'\n')
with gzip.open('RT_RECEIPTS.txt.gz','wb') as out:
 for mode in ['smoke','full']:
  for path in sorted((root/mode).rglob('*')):
   if path.is_file() and path.name!="grid.csv" and (mode=='smoke' or path.suffix!='.csv' or path.name=='WINDOWS.csv'):
    out.write(str(path.relative_to(root)).encode()+b'\n'+path.read_bytes()+b'\n')
print(pd.DataFrame(rows.values()).T)
print(pd.DataFrame(gates))
