import sys,gzip,hashlib
from pathlib import Path
sys.path.insert(0,str(Path('../m4_rt').resolve()))
src=Path('../m4_rt/evaluate_rt.py').read_text()
exec(src.split(" if arm in ['Geo','Shuffle']")[0]+src[src.index(" f.to_csv"):src.index(" if arm=='A':")])
import tarfile
hist=pd.read_csv('../m1_centroid/COMPARISON.csv').set_index(['direction','arm'])
fig,axes=plt.subplots(3,2,figsize=(14,10),layout='constrained')
ds=[];cost=[];gates=[];event=[];diff=[]
arms=['Full','Fast']+[a+b for a in 'HUP' for b in ['7','19','31']]
for j,k in enumerate(pairs):
 ax=axes[:,j]
 measure(k,'Fast',ax)
 fast=pd.read_csv(dst/(k+'_Fast.csv.gz'))
 for arm in arms:
  name=k+'_'+arm
  d=root/'full'/name if arm=='Fast' else Path.home()/({'F':'m7_radix_ws','H':'m7_radix_ws','U':'m7_natural_ws','P':'m1_centroid_ws'}[arm[0]])/'run/full'/name
  if arm=='Fast':
   rec=rows[k,arm];f=fast.copy()
   for file in ['zero','desk.csv']:(dst/(name+'_'+file+'.gz')).write_bytes(gzip.compress((d/file).read_bytes(),mtime=0))
  else:
   rec=hist.loc[k,arm].to_dict()
   src={'F':'../m7_radix','H':'../m7_radix','P':'../m1_centroid','U':str(Path.home()/'m7_natural_ws/docs/m7_natural')}[arm[0]]
   f=pd.read_csv(Path(src)/'archive'/(name+'.csv.gz'))
  b=pd.read_csv(d/'desk.csv')
  assert np.array_equal(f.stamp,fast.stamp) and np.array_equal(b.timestamp,f.stamp)
  target=fast.points if arm in arms[:2] else fast.points//2
  assert np.array_equal(f.points,target) and len(f)==rec['n'] and f.valid.sum()==rec['updates']
  assert abs(rms(f.error_m)-rec['ate'])<1e-9 and abs(rms(f.along_m)-rec['along'])<1e-9
  assert abs(f.core_ms.median()-rec['core_median'])<1e-7 and abs(f.core_ms.quantile(.95)-rec['core_p95'])<1e-7
  f['front_ms']=b.front_ms
  for col in ['front_ms','match_ms','total_ms','core_ms','load_ms','points','hits','iter']:
   cost.append(dict(direction=k,arm=arm,metric=col,**stats(f[col])))
  r={key:rec[key] for key in 'n ate rpe along across vertical events duration updates rss_mib process_hz core_median core_p95 mean median p95 maximum'.split()}
  r.update(direction=k,arm=arm,front=f.front_ms.median(),match=f.match_ms.median(),total=f.total_ms.median(),total95=f.total_ms.quantile(.95),rejects=len(f)-f.valid.sum(),points=f.points.mean(),hits=f.hits.mean(),reduction=1-f.points.sum()/fast.points.sum())
  ds.append(r)
  if k=='west':
   x=f[f.elapsed_s.between(88.666,110.286)]
   assert len(x)==209
   event.append(dict(arm=arm,n=len(x),along=rms(x.along_m),ate=rms(x.error_m),max_error=x.error_m.max(),updates=x.valid.sum(),core=x.core_ms.median()))
  if arm in arms[:2]:
   ax[0].plot(f.x,f.y,label=arm,lw=1)
   ax[1].plot(f.elapsed_s,f.error_m,label=arm,lw=.8)
   ax[2].plot(f.elapsed_s,f.along_m,label=arm,lw=.8)
   if arm=='Full':
    dev=np.linalg.norm(f[['x','y','z']]-fast[['x','y','z']],axis=1)
    diff.append(dict(direction=k,median=np.median(dev),p95=np.quantile(dev,.95),maximum=max(dev)))
 for i,t in enumerate(['Track (m)','Position error (m)','Along error (m)']):
  ax[i].set_title(k+' / '+t);ax[i].grid(alpha=.2);ax[i].legend()
  if i:ax[i].set_xlabel('Time (s)')
fig.savefig('tracks.png',dpi=105)
data=pd.DataFrame(ds)
for k,sub in data.groupby('direction'):
 t=sub.set_index('arm')
 for arm in arms[1:]:
  for base in (['Full'] if arm=='Fast' else arms[:2]):
   a,c=t.loc[arm],t.loc[base]
   ratio={q:a[q]/c[q]-1 for q in ['ate','along','rpe','core_median','core_p95']}
   ok=max(ratio[q] for q in ['ate','along','rpe'])<=.05 and a.events<=c.events and a.duration<=c.duration
   timing=ratio['core_median']<=-.30 and ratio['core_p95']<=.05
   gates.append(dict(direction=k,arm=arm,base=base,accuracy=ok,timing=timing if arm!='Fast' else None,qualified=ok and (arm=='Fast' or (timing and a.reduction>=.50)),**ratio))
g=pd.DataFrame(gates)
ok=bool(g[g.arm=='Fast'].qualified.all())
win=[a for a in 'HUP' if ok and g[g.arm.str.startswith(a)].qualified.all()]
print(data[['direction','arm','ate','rpe','along','front','match','core_median','core_p95','events']].round(5).to_string(index=False))
print(g[g.arm=='Fast'].to_string(index=False))
print(g[g.base=='Fast'].astype({'timing':int}).groupby(g.arm.str[0]).agg({'accuracy':'sum','timing':'sum','qualified':'sum','core_median':['min','max']}))
for table,name in [(data,'EXPERIMENT_RESULTS'),(g,'GATES'),(pd.DataFrame(cost),'RUNTIME_RESULTS'),(pd.DataFrame(event),'WEST_EVENT'),(pd.DataFrame(diff),'POSTERIOR_DELTA')]:table.to_csv(name+'.csv',index=False)
Path('results.json').write_text(json.dumps(dict(fast_control=ok,qualified_methods=win,verdict='PASS' if win else 'FAIL',ROS1='NOT_RUN',Orin='NOT_RUN',gates=json.loads(g.to_json(orient='records'))),indent=2))
fig,ax=plt.subplots(2,2,figsize=(13,7),layout='constrained')
for i,k in enumerate(pairs):
 z=data[data.direction==k]
 ax[0,i].bar(z.arm,z.core_median,color=['gray','teal']+['steelblue']*3+['orange']*3+['purple']*3)
 ax[0,i].axhline(z.core_median.iloc[1]*.7,color='red',ls='--',label='70% Fast');ax[0,i].legend();ax[0,i].set_title(k+' / median core (ms)')
 for base in arms[:2]:
  w=g[(g.direction==k)&(g.base==base)&(g.arm!='Fast')]
  ax[1,i].plot(w.arm,-100*w.core_median,'o-',label=base)
 ax[1,i].axhline(30,color='red',ls='--');ax[1,i].set_ylabel('Median reduction (%)');ax[1,i].legend()
fig.savefig('cost.png',dpi=125)
with tarfile.open('receipts.tar.gz','w:gz') as t:
 for p in root.rglob('*'):
  if p.is_file() and p.relative_to(root).parts[0] in ['fixed','smoke','full'] and not (p.parent.parent.name=='full' and p.name in ['zero','frames.csv','desk.csv']):t.add(p,arcname=str(p.relative_to(root)))
