import sys,gzip,hashlib
from pathlib import Path
sys.path.insert(0,str(Path('../m4_rt').resolve()))
src=Path('../m4_rt/evaluate_rt.py').read_text()
exec(src.split(" if arm in ['Geo','Shuffle']")[0]+src[src.index(" f.to_csv"):src.index(" if arm=='A':")])
arms=['Full','D7','S7','D19','S19','D31','S31']
past=pd.read_csv('../m7_radix/EXPERIMENT_RESULTS.csv').set_index(['direction','arm'])
fig,axes=plt.subplots(3,2,figsize=(14,10),layout='constrained')
gates=[];fixed=[]
for j,k in enumerate(pairs):
 ax=axes[:,j]
 m=json.loads((root/k/'contract.json').read_text())
 t,p,r=read_reference(root/m['query']/'lidar_poses.csv','Boreas')
 p-=m['origin']
 ax[0].plot(*p[:,:2].T,'k--',label='Reference')
 base=np.loadtxt(Path.home()/'m7_radix_ws/run/full'/(k+'_H7')/'zero',delimiter=',')
 for arm in ['D7','S7']:
  folder=root/'fixed'/(k+'_'+arm)
  mat=np.loadtxt(folder/'frames.csv',delimiter=',',skiprows=1)
  for x,(_,row) in zip(mat,pd.read_csv(folder/'selection.csv').iterrows()):
   idx=int(x[1]);assert np.array_equal(x[9:25],base[idx,1:17])
   co=base[idx,17:33].reshape(4,4)[:3,3]-p[idx]
   err=x[25:].reshape(4,4)[:3,3]-p[idx]
   fixed.append(dict(direction=k,arm=arm,frame=idx,points=x[4],hits=x[7],fine=x[8],coarse_axial=co@m['axis'],axial=err@m['axis'],coarse_3d=np.linalg.norm(co),error=np.linalg.norm(err),**row.to_dict()))
 for arm in arms:
  name=k+'_'+arm
  measure(k,arm,ax)
  folder=root/'full'/name
  f=pd.read_csv(dst/(name+'.csv.gz'))
  b=pd.read_csv(folder/'desk.csv')
  rec=rows[k,arm]
  if arm=='Full':
   b['compensated']=b.raw_count;b['source']=f.points;b['pick_ms']=0
  else:
   h=pd.read_csv('../m7_radix/archive/'+k+'_H'+arm[1:]+'.csv.gz')
   assert np.array_equal(h.id_hash,b.id_hash)
   v=pd.read_csv(folder/'selection.csv')
   f=f.join(v)
   rec.update(qualified=v.qualified.sum(),different=v.different.sum(),exposed=((f.fine>0)&(v.different==1)).sum(),
      eligible=v.eligible.sum(),singletons=v.singletons.sum(),selected=v.selected.sum(),common=v.common.sum(),
      fine_share=f.fine.sum()/f.hits.sum(),probe_mean=v.probe_n.mean(),probe_ms=v.probe_ms.median(),
      selection_ms=v.selection_ms.median(),extra_ms=(v.selection_ms+v.probe_ms).median())
  assert np.array_equal(t,b.timestamp)
  f=f.join(b.drop(columns=['timestamp','max_xyz','group_ok'],errors='ignore'))
  f.to_csv(dst/(name+'.csv.gz'),index=False,compression={'method':'gzip','mtime':0})
  rec.update(input_mean=f.source.mean(),selected_mean=f.points.mean(),reduction=1-f.points.sum()/f.source.sum(),
   raw_mean=f.raw_count.mean(),moved_mean=f.compensated.mean(),hits_mean=f.hits.mean(),iter_mean=f['iter'].mean(),
   pick_median=f.pick_ms.median(),front_median=f.front_ms.median(),match_median=f.match_ms.median(),
   e2e_median=f.total_ms.median(),e2e_p95=f.total_ms.quantile(.95))
  for key in ['source','raw_count','compensated','pick_ms','front_ms','selection_ms','probe_ms','probe_n','eligible','common','selected']:
   if key in f:runtime.append(dict(direction=k,arm=arm,subset='all',n=len(f),metric=key,**stats(f[key])))
  ax[0].plot(f.x,f.y,label=arm,alpha=.85)
  for a,key in zip(ax[1:],['error_m','along_m']):a.plot(f.elapsed_s,f[key],label=arm,alpha=.8,lw=.75)
 for seed in ['7','19','31']:
  c=rows[k,'D'+seed];s=rows[k,'S'+seed];a=rows[k,'Full'];h=past.loc[k,'H'+seed]
  bases=dict(half=h,shuffle=s,full=a)
  gates.append(dict(direction=k,seed=seed,exposure=min(c['exposed'],s['exposed'])>=20,
   gain=all(c['along']<=.9*y['along'] for y in [s,h]),
   noninferior=all(c[q]<=1.05*y[q] for y in bases.values() for q in ['ate','rpe','along']),
   events=c['events']==0,points=c['reduction']>=.5,median=c['core_median']<=.7*a['core_median'],
   p95=c['core_p95']<=1.05*a['core_p95'],
   **{q+'_'+tag+'_pct':100*(c[q]/y[q]-1) for tag,y in bases.items() for q in ['ate','rpe','along','core_median','core_p95']}))
 for i,label in enumerate(['Path (m)','3D error (m)','Along (m)']):
  ax[i].set_title(k+' / '+label);ax[i].grid(alpha=.25);ax[i].legend();ax[i].set_xlabel('Time (s)' if i else 'Easting (m)')
 ax[1].axhline(.5,color='black',ls='--',lw=.7)
fig.savefig('tunnels.png',dpi=125)
d=pd.DataFrame(rows.values());g=pd.DataFrame(gates)
for table,file in [(d,'EXPERIMENT_RESULTS'),(g,'GATES'),(pd.DataFrame(runtime),'RUNTIME_RESULTS'),(pd.DataFrame(fixed),'FIXED_STATE')]:
 table.to_csv(file+'.csv',index=False)
passed=g[['exposure','noninferior','events','points','median','p95']].all().all() and g[g.direction=='west'].gain.sum()>=2
report=dict(verdict='PASS' if passed else 'FAIL',gates=json.loads(g.to_json(orient='records')),results=json.loads(d.to_json(orient='records')),ROS1='NOT_RUN',Orin='NOT_RUN')
Path('results.json').write_text(json.dumps(report,indent=2)+'\n')
fig,axes=plt.subplots(2,3,figsize=(14,7),layout='constrained')
for ax,k in zip(axes,pairs):
 x=d[d.direction==k].set_index('arm').loc[arms]
 for a,keys,title in zip(ax,[['qualified','exposed','fine_frames'],['front_median','match_median','core_median','core_p95'],['ate','along','rpe']],['Frames','Time (ms)','RMSE (m)']):
  x[keys].plot.bar(ax=a,rot=0,fontsize=9)
  a.set_title(k+' / '+title);a.legend(fontsize=7);a.grid(axis='y',alpha=.23);a.set_xlabel('')
 ax[1].axhline(.7*x.loc['Full','core_median'],ls='--',color='black')
fig.savefig('cost.png',dpi=125)
with gzip.open('RECEIPTS.txt.gz','wb') as out:
 for mode in ['fixed','smoke','full']:
  for file in sorted((root/mode).rglob('*')):
   if file.name=='grid.csv':out.write((str(file.relative_to(root))+' sha256 '+hashlib.sha256(file.read_bytes()).hexdigest()+'\n').encode());continue
   if file.name=='zero' and mode=='full':
    (dst/(file.parent.name+'_matrices.gz')).write_bytes(gzip.compress(file.read_bytes(),mtime=0));continue
   if file.is_file() and (mode!='full' or file.suffix!='.csv'):out.write(str(file.relative_to(root)).encode()+b'\n'+file.read_bytes()+b'\n')
print(g.round(3).to_string(index=False))
