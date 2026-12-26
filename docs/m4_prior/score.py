from pathlib import Path
import sys,gzip
sys.path.insert(0,str(Path('../m4_rt').resolve()))
src=Path('../m4_rt/evaluate_rt.py').read_text()
exec(src.split(" if arm in ['Geo','Shuffle']")[0]+src[src.index(" f.to_csv"):src.index(" if arm=='A':")])
old=Path.home()/'m4_deskew_ws/run/full'
hist=pd.read_csv('../m4_deskew/archive/RESULTS.csv').set_index(['direction','arm'])
fig,axs=plt.subplots(3,2,figsize=(14,10),layout='constrained')
fixed=[]; intervals=[]; gates=[]
for j,k in enumerate(pairs):
 m=json.loads((root/k/'contract.json').read_text())
 t,p,r=read_reference(root/m['query']/'lidar_poses.csv','Boreas')
 p-=m['origin']
 ax=axs[:,j]
 ax[0].plot(*p[:,:2].T,'k--',label='Reference')
 for arm in ['A','H0c','Uniform']:
  name=k+'_'+arm
  folder=root/'full'/name
  if arm!='Uniform' and not folder.exists():folder.symlink_to(old/name)
  if arm!="Uniform" and not folder.with_suffix(".time").exists():folder.with_suffix(".time").symlink_to(old/(name+".time"))
  measure(k,arm,ax)
  f=pd.read_csv(dst/(name+'.csv.gz'))
  assert np.array_equal(f.stamp,t)
  rec=rows[k,arm]
  if arm!='Uniform':
   for field in ['ate','along','rpe','duration','core_median']:assert abs(hist.loc[(k,arm),field]-rec[field])<1e-8
  if arm!='A':
   tag='Full' if arm=='H0c' else arm
   mat=np.loadtxt(root/'fixed'/(k+'_'+tag)/'frames.csv',delimiter=',',skiprows=1)
   for x in mat:
    idx=int(x[0]);err=x[5:].reshape(4,4)[:3,3]-p[idx]
    fixed.append(dict(direction=k,arm=arm,frame=idx,points=x[2],iterations=x[3],hits=x[4],axial=err@m['axis'],error=np.linalg.norm(err)))
  rate=f.hits/f.points
  rec.update(points=f.points.mean(),hits=f.hits.mean(),min_support=rate.min(),iters=f['iter'].mean(),total_median=f.total_ms.median(),total_p95=f.total_ms.quantile(.95))
  if k=='west':
   mask=f.elapsed_s.between(88.666,110.286)
   intervals.append(dict(arm=arm,n=mask.sum(),along=rms(f.along_m[mask]),ate=rms(f.error_m[mask]),peak=f.error_m[mask].max(),min_support=rate[mask].min(),updates=f.valid[mask].sum()))
  ax[0].plot(f.x,f.y,label=arm)
  for a,key in zip(ax[1:],['error_m','along_m']):a.plot(f.elapsed_s,f[key],label=arm,lw=.75)
  if arm=='Uniform':
   (dst/(name+'_matrices.gz')).write_bytes(gzip.compress((folder/'zero').read_bytes(),mtime=0))
 for i,label in enumerate(['Path (m)','3D error (m)','Along (m)']):
  ax[i].set_title(k+' / '+label);ax[i].grid(alpha=.25);ax[i].legend();ax[i].set_xlabel('Time (s)' if i else 'Easting (m)')
  if i and k=='west':ax[i].axvspan(88.666,110.286,color='red',alpha=.1)
 ax[1].axhline(.5,color='black',ls='--',lw=.7)
 for test,base in [('Uniform','H0c'),('H0c','Uniform')]:
  a,b=rows[k,test],rows[k,base]
  new=sum(not any(x<=hi and y>=lo for lo,hi in events[k,base]) for x,y in events[k,test])
  gates.append(dict(direction=k,test=test,base=base,**{q+'_pct':100*(a[q]/b[q]-1) for q in ['ate','along','rpe','core_median','core_p95']},
    accuracy=a['ate']<=1.05*b['ate'] and a['rpe']<=1.05*b['rpe'] and a['along']<=(.9 if k=='west' else 1.05)*b['along'],
    events_ok=new==0 and a['events']<=b['events'] and a['duration']<=b['duration'],
    cost=a['core_median']<=1.05*b['core_median'] and a['core_p95']<=1.05*b['core_p95']))
fig.savefig('comparison.png',dpi=120)
d=pd.DataFrame(rows.values());g=pd.DataFrame(gates)
for tab,name in [(d,'EXPERIMENT_RESULTS'),(g,'GATES'),(pd.DataFrame(intervals),'WEST_EVENT'),(pd.DataFrame(fixed),'FIXED_STATE'),(pd.DataFrame(runtime),'RUNTIME_RESULTS')]:
 tab.to_csv(name+'.csv',index=False)
winners=[arm for arm,x in g.groupby('test') if len(x)==2 and x[['accuracy','events_ok','cost']].all().all()]
passed=bool(winners)
hdl=pd.read_csv('../hdl_deskew/EXPERIMENT_RESULTS.csv').query('arm=="HDLc"')
assert len(hdl)==2
cols='direction arm n ate along rpe events duration updates core_median core_p95 rss_mib process_hz'.split()
pd.concat([d[cols],hdl[cols]]).to_csv('SYSTEMS.csv',index=False)
Path('results.json').write_text(json.dumps(dict(winners=winners,verdict='PASS' if passed else 'FAIL',gates=json.loads(g.to_json(orient='records')),results=json.loads(d.to_json(orient='records')),events={k+'_'+a:[[(int(x)-int(pd.read_csv(dst/(k+'_'+a+'.csv.gz')).stamp.iloc[0]))*1e-9 for x in pair] for pair in v] for (k,a),v in events.items()},ROS1='NOT_RUN',Orin='NOT_RUN'),indent=2)+'\n')
with gzip.open('RECEIPTS.txt.gz','wb') as out:
 for mode in ['fixed','smoke','full']:
  for file in sorted((root/mode).rglob('*')):
   if file.is_file() and file.name!='zero' and not (mode=='full' and file.name=='frames.csv'):out.write(str(file.relative_to(root)).encode()+b'\n'+file.read_bytes()+b'\n')
print(d['direction arm n ate along rpe events duration updates core_median core_p95 maximum min_support rss_mib process_hz'.split()].round(6).to_string(index=False))
print(g);print(pd.DataFrame(intervals))
