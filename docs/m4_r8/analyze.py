from pathlib import Path
import pandas as pd,numpy as np,json,hashlib,re
old=Path('../m4_r6/eval.py').resolve()
exec(old.read_text().split('def rms')[0])
w=Path('../../run')
def rms(a):return np.sqrt(np.nanmean(np.square(a)))
def pose(a,k):
 return a[[k+str(i)+str(j) for i in range(4) for j in range(4)]].values.reshape(-1,4,4)
def timing(ds,arm,key,v):
 return dict(dataset=ds,arm=arm,metric=key,n=len(v),mean=v.mean(),median=v.median(),p95=v.quantile(.95),maximum=v.max())
maps=[];frames=[];scores=[];runtime=[];events=[];fixed=[]
r6=pd.read_csv('../m4_r6/FULL_LOCALIZATION_RESULTS.csv')
mr=pd.read_csv('../m4_r6/MAP_SCALE_RECEIPT.csv')
r7=pd.read_csv('../m4_r7/SAME_STATE_FINE_TERMINALS.csv')
for ds,src in data.items():
 t=np.loadtxt(src/'scans.tsv',usecols=0,dtype=np.int64)
 good,p,r=truth(ds,t)
 valid=np.flatnonzero(good);j=valid[nearest(t[valid],t[valid]+10**9)]
 ok=(j>valid)&(abs(t[j]-t[valid]-10**9)<=60000000)
 i,j=valid[ok],j[ok]
 def motion(x,R):return np.einsum('nji,nj->ni',R[i],x[j]-x[i])
 frozen=mr[(mr.dataset==ds)&(mr.arm=='A')].iloc[0]
 path={'Boreas':src/'map.pcd','FusionPortable':P/'p64_r3_q11_r5_ws/run/corridor_complete/ndt_map_v015.pcd'}.get(ds,P/'p64_r3_q11_r5_t13_ws/run/iilabs_map/map.pcd')
 assert hashlib.sha256(path.read_bytes()).hexdigest()==frozen.sha256
 baseline=pd.read_csv(P/'m4_r6_ws/run'/ds/'C/layers.csv')
 for arm in ['H0','H1']:
  d=w/'full'/ds/arm
  a=pd.read_csv(d/'trajectory.csv')
  b=pd.read_csv(d/'layers.csv')
  assert all(np.array_equal(q,t) for q in (a.stamp_ns,b.stamp_ns,baseline.stamp_ns))
  assert np.array_equal(b.input,baseline.input) and np.array_equal(a.updates,b.updates) and np.array_equal(b.updates,b.hits>=250)
  assert b.it.between(0,35).all() and (b.end<=b.initial+1e-8).all() and b.fine_mass.between(0,b.input).all()
  assert (b.fine.sum()>0)==(arm=='H1')
  m=pd.read_csv(d/'stats').iloc[0].to_dict()
  assert m['points']==frozen.points and m['legal']==frozen.legal and m['coarse_pts']+m['fine_pts']==frozen.points_in_legal
  maps.append(dict(dataset=ds,arm=arm,**m,split_fraction=1-m['parents']/m['legal'],load_ms=float((d/'load').read_text()),sha256=frozen.sha256))
  if ds!='Slippage':
   f=w/'fixed'/ds/arm
   u=pd.read_csv(f/'layers.csv')
   raw=np.loadtxt(f/'fixed',skiprows=1,delimiter=',')
   target=r7[r7.ds==ds].set_index('frame').loc[u.frame]
   assert np.allclose(pose(target,'c').reshape(-1,16),raw[:,1:17],atol=1e-7,rtol=0)
   u['dataset']=ds;u['arm']=arm;u['valid']=target.valid.values
   u['diff_err']=float(re.search('finite_diff (\\S+)',f.with_suffix('.log').read_text())[1])
   u['seed_error']=target.ec.values
   u['end_error']=np.linalg.norm(raw[:,[20,24,28]]-target[['x','y','z']].values,axis=1)
   fixed.append(pd.concat([u,pd.DataFrame(raw[:,17:],columns=['T'+str(k) for k in range(16)])],axis=1))
  s=d.with_suffix('.time').read_text();assert 'Exit status: 0' in s
  wall=0
  for v in re.search(r'Elapsed .*?: (\S+)',s)[1].split(':'):wall=wall*60+float(v)
  rss=int(re.search(r'Maximum resident set size .*?: (\d+)',s)[1])
  mat=pose(a,'state');assert np.isfinite(mat).all()
  pos=mat[:,:3,3];rot=mat[:,:3,:3]
  e=np.linalg.norm(pos-p,axis=1);e[~good]=np.nan
  v=np.full(len(t),np.nan);v[i]=np.linalg.norm(motion(pos,rot)-motion(p,r),axis=1)
  loss=losses(t[good],e[good])
  for l,h in loss:events.append([ds,arm,(l-t[0])/1e9,(h-t[0])/1e9])
  b['dataset']=ds;b['arm']=arm;b['t']=(t-t[0])*1e-9;b['ape']=e;b['rpe']=v;b['core_ms']=b.total_ms-b.load_ms
  b['fine_fraction']=b.fine/b['hits'].replace(0,np.nan)
  frames.append(pd.concat([b,a.filter(regex='^state|^pred|^ndt')],axis=1))
  scores.append(dict(dataset=ds,arm=arm,frames=len(a),pairs=sum(good),ATE=rms(e),RPE=rms(v),RPE_pairs=len(i),p95=np.nanpercentile(e,95),maximum=np.nanmax(e),events=len(loss),duration=sum(h-l for l,h in loss)/1e9,updates=b.updates.sum(),input=b.input.mean(),effective=b.hits.mean(),fine=b.fine.mean(),fine_ratio=b.fine.sum()/b.hits.sum(),fine_mass=b.fine_mass.sum()/b.input.sum(),iterations=b.it.mean(),accepted=b.moves.mean(),core_ms=b.core_ms.median(),p95_ms=b.core_ms.quantile(.95),Hz=len(t)/wall,RSS_KiB=rss))
  for key in ('core_ms','total_ms','match_ms','load_ms','updated','reject','error_gt_05','error_le_05'):
   vals=b[key] if key in b else b.core_ms[{'updated':b.updates==1,'reject':b.updates==0,'error_gt_05':e>.5,'error_le_05':e<=.5}[key]]
   if len(vals):runtime.append(dict(**timing(ds,arm,key,vals),RSS_KiB=rss,wall_s=wall,hz=len(t)/wall))
s=pd.DataFrame(scores)
for arm in ['H0','H1']:
 for ds in data:
  x=s[(s.dataset==ds)&(s.arm==arm)].iloc[0];y=r6[(r6.dataset==ds)&(r6.arm=='A')].iloc[0]
  assert x.pairs==y.pairs and x.RPE_pairs==y.RPE_pairs
pd.DataFrame(maps).to_csv('MAP_HIERARCHY_RECEIPT.csv',index=False)
pd.DataFrame(runtime).to_csv('RUNTIME_RESULTS.csv',index=False)
pd.concat(fixed).to_csv('FIXED_STATE_RESULTS.csv',index=False)
pd.DataFrame(events,columns='dataset arm start end'.split()).to_csv('events.csv',index=False)
a=pd.concat([r6,s]);a.to_csv('FULL_LOCALIZATION_RESULTS.csv',index=False)
print(s.round(5).to_string(index=False),flush=True)
f=pd.concat(frames);f.to_csv('FRAMEWISE_SCALE_RESULTS.csv.gz',index=False,compression={'method':'gzip','compresslevel':3})
print(f[(f.dataset=='Boreas')&(f.t>=908)].groupby('arm').ape.agg(['size',rms,'max']))
