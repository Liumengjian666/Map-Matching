"""Offline only. No matching executable reads this file or its output."""
from pathlib import Path
exec(Path('../m4_r6/eval.py').read_text().split('def rms')[0])
import shutil
assert (run/'full/PASS').is_file()
dst=Path('archive');dst.mkdir(exist_ok=True)
prior=pd.read_csv('../m4_r9/FULL_LOCALIZATION_RESULTS.csv').set_index(['dataset','arm'])
arms=['HDL','A','H0c'];windows=['east','west','turn'];sets=['FusionPortable',*windows,'Slippage']
frames={};summary=[];timing=[];events=[];gates=[];modes=[];wall={};ram={}
def rms(v):return np.sqrt(np.nanmean(v**2))
def stats(x):return dict(mean=x.mean(),median=x.median(),p95=x.quantile(.95),maximum=x.max())
def histpose(a):
 return a[[f'state{i}{j}' for i in range(4) for j in range(4)]].values.reshape(-1,4,4)
def walltime(log):
 s=0
 for x in re.search(r'Elapsed .*?: (\S+)',log)[1].split(':'):s=60*s+float(x)
 return s
for ds in sets:
 t=np.loadtxt(data[ds]/'scans.tsv',usecols=0,dtype=np.int64)
 valid,p,r=truth(ds,t)
 ids=np.flatnonzero(valid);j=ids[nearest(t[ids],t[ids]+10**9)]
 ok=(j>ids)&(abs(t[j]-t[ids]-10**9)<=60000000);i,j=ids[ok],j[ok]
 def rel(x,R):return np.einsum('nji,nj->ni',R[i],x[j]-x[i])
 for arm in arms:
  if arm=='HDL':
   d=run/'full'/ds
   a=pd.read_csv(d/'frames.csv',float_precision='round_trip')
   assert np.array_equal(a.stamp,t)
   x=a[['x','y','z']].values;R=Rotation.from_quat(a[['qx','qy','qz','qw']].values).as_matrix()
   log=(d/'time').read_text()
   f=a.rename(columns=dict(valid='updates',filter_ms='frontend_ms',iter='iterations'))
   for mode in ['fixed','smoke','full']:
    for file in (run/mode/ds).iterdir():
     if file.name=='frames.csv' and mode!='smoke':continue
     shutil.copy(file,dst/(ds+'_'+mode+'_'+file.name+'.txt'))
  else:
   old=arm=='A'
   d=P/'m4_r6_ws/run'/ds/'A' if old else P/'m4_r9_ws/run/full'/ds/'H0'
   a=pd.read_csv(d/'trajectory.csv')
   b=pd.read_csv(d/'layers.csv')
   assert np.array_equal(a.stamp_ns,t) and np.array_equal(b.stamp_ns,t)
   mat=histpose(a);x=mat[:,:3,3];R=mat[:,:3,:3]
   log=Path(str(d)+('.time.txt' if old else '.time')).read_text()
   load=pd.read_csv(d/'t11_paths.csv').load_ms if old else b.load_ms
   f=pd.DataFrame(dict(frame=a.frame,stamp=t,points=b.input,updates=a.updates,iterations=b.i1 if old else b.it,load_ms=load,total_ms=a.total_s*1000 if old else b.total_ms,match_ms=b.correct_ms if old else b.match_ms,effective=b.n1 if old else b.hits,x=x[:,0],y=x[:,1],z=x[:,2]))
   f[['qx','qy','qz','qw']]=Rotation.from_matrix(R).as_quat()
  assert 'Exit status: 0' in log
  wall[ds,arm]=walltime(log);ram[ds,arm]=int(re.search(r'Maximum resident set size .*?: (\d+)',log)[1])/1024
  f['dataset']=ds;f['sec']=(t-t[0])*1e-9;f['core_ms']=f.total_ms-f.load_ms
  f['has_ref']=valid;f['rpe']=np.nan;f.loc[i,'rpe']=np.linalg.norm(rel(x,R)-rel(p,r),axis=1)
  f[['ref_x','ref_y','ref_z']]=np.where(valid[:,None],p,np.nan)
  f[['ex','ey','ez']]=np.where(valid[:,None],x-p,np.nan)
  f['error']=np.where(valid,np.linalg.norm(x-p,axis=1),np.nan)
  f['event']=False
  for l,h in losses(t[valid],f.error.values[valid]):
   m=(t>=l)&(t<=h)
   f.loc[m,'event']=True;events.append(dict(dataset=ds,arm=arm,lo=l,hi=h,start=(l-t[0])/1e9,end=(h-t[0])/1e9,n=m.sum(),seconds=(h-l)/1e9))
  if arm!='HDL':
   expect=prior.loc[ds,arm]
   for k,y in dict(ATE=rms(f.error),RPE=rms(f.rpe),pairs=valid.sum(),RPE_pairs=len(i),core_ms=f.core_ms.median(),p95_ms=f.core_ms.quantile(.95)).items():
    assert np.isclose(y,expect[k],rtol=0,atol=1e-8),(ds,arm,k,y,expect[k])
   assert np.array_equal(f.points,frames[ds,'HDL'].points)
  frames[ds,arm]=f
  f.to_csv(dst/(ds+'_'+arm+'.csv.gz'),index=False,compression={'method':'gzip','mtime':0})
for ds in sets+['OMNI']:
 keys=windows if ds=='OMNI' else [ds]
 result={}
 for arm in arms:
  f=pd.concat([frames[k,arm] for k in keys],ignore_index=True)
  if ds=='OMNI':frames[ds,arm]=f
  ep=[e for e in events if e['dataset'] in keys and e['arm']==arm]
  v=f.error.dropna()
  result[arm]=dict(dataset=ds,arm=arm,frames=len(f),pairs=len(v),ATE=rms(v),RPE=rms(f.rpe),RPE_pairs=f.rpe.count(),events=len(ep),duration=sum(e['seconds'] for e in ep),updates=f.updates.sum(),points=f.points.mean(),effective=f.effective.mean() if arm!='HDL' else None,iterations=f.iterations.mean(),unconverged=(f.converged==0).sum() if arm=='HDL' else None,core_ms=f.core_ms.median(),p95_ms=f.core_ms.quantile(.95),Hz=len(f)/sum(wall[k,arm] for k in keys),rss_mib=max(ram[k,arm] for k in keys),**stats(v))
  summary.append(result[arm])
  for metric in ['core_ms','total_ms','match_ms','load_ms','frontend_ms','points','iterations','ex','ey','ez']:
   if metric in f:timing.append(dict(dataset=ds,arm=arm,metric=metric,n=f[metric].count(),**stats(f[metric].dropna())))
 for base in ('HDL','A'):
  v=result['H0c'];b=result[base]
  common=~(frames[ds,'H0c'].event|frames[ds,base].event)
  for arm in ['H0c',base]:
   u=frames[ds,arm].core_ms[common]
   modes.append(dict(dataset=ds,arm=arm,baseline=base,n=len(u),**stats(u)))
  l,h=modes[-2:]
  pct={m:100*(v[m]/b[m]-1) for m in ['ATE','RPE','core_ms','p95_ms']}
  ni=max(pct['ATE'],pct['RPE'])<=5 and v['events']==0 and v['duration']<=b['duration']
  gain=ni and (min(pct['ATE'],pct['RPE'])<=-10 or (b['duration']>0 and v['duration']<=.8*b['duration']))
  cost=pct['core_ms']<=-30 and pct['p95_ms']<=5 and l['median']<=.7*h['median'] and l['p95']<=1.05*h['p95']
  gates.append(dict(dataset=ds,base=base,noninferior=ni,gain=gain,cost=cost,**pct))
g=pd.DataFrame(gates);z=pd.DataFrame(summary)
for name,df in [('EXPERIMENT_RESULTS',z),('RUNTIME_RESULTS',pd.DataFrame(timing)),('EVENTS',pd.DataFrame(events,columns='dataset arm lo hi start end n seconds'.split())),('PAIRED_TIME',pd.DataFrame(modes)),('GATES',g)]:df.to_csv(name+'.csv',index=False)
h=g.query("base=='HDL'")
acc=bool(g.noninferior.all());gain=bool(h.iloc[0].gain);cost=bool(h.cost.all())
rt=pd.read_csv('../hdl_deskew/EXPERIMENT_RESULTS.csv').query("arm in ['A','H0c','HDLc']").rename(columns=dict(direction='dataset',ate='ATE',rpe='RPE',n='frames',process_hz='Hz',core_median='core_ms',core_p95='p95_ms'))
rt['dataset']='Boreas_RT_'+rt.dataset;rt['pairs']=rt.frames
pd.concat([z,rt])[['dataset','arm','frames','pairs','ATE','RPE','events','duration','points','core_ms','p95_ms','Hz','rss_mib']].to_csv('THREE_DATASETS.csv',index=False)
Path('results.json').write_text(json.dumps(dict(verdict='PASS' if acc and gain and cost else 'FAIL',indoor_noninferiority=acc,corridor_gain=gain,cost_screen=cost,adaptive='NOT_TESTED',ROS1='NOT_RUN',Orin='NOT_RUN',gates=json.loads(g.to_json(orient='records')),results=json.loads(z.to_json(orient='records'))),indent=2)+'\n')
print(g.round(3).to_string(index=False))
