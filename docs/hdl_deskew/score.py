"""Sealed outputs only, no alignment or reference-based frame exclusion."""
import json,sys,re,shutil
from pathlib import Path
import numpy as np,pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
sys.path.insert(0,'../hdl_rt')
from evaluate import losses,nearest,read_reference,Rotation
root=Path('../../run').resolve()
hist=Path.home()/'m4_deskew_ws/run'
raw=Path.home()/'m4_rt_ws/run'
old=Path.home()/'classic_hdl_ws/run'
paired=[];segments=[];gainrows=[]
out=Path('archive');out.mkdir(exist_ok=True)
rows=[];rt=[];events=[];gates=[]
def rms(v):return np.sqrt(np.mean(np.square(v)))
def stats(v):return dict(mean=v.mean(),median=np.median(v),p95=np.percentile(v,95),maximum=v.max())
def wall(text):
 s=re.search(r'Elapsed .*?\):\s*([\d:.]+)',text)[1].split(':')
 return sum(float(x)*60**i for i,x in enumerate(s[::-1]))
fig,ax=plt.subplots(4,2,figsize=(14,12),constrained_layout=True)
for j,k in enumerate(['east','west']):
 m=json.loads((hist/k/'contract.json').read_text())
 t,p,r=read_reference(hist/m['query']/'lidar_poses.csv','Boreas')
 p-=m['origin'];axis=np.array(m['axis']);sec=(t-t[0])/1e9
 b=nearest(t,t+10**9);a=np.flatnonzero((b>np.arange(len(t)))&(abs(t[b]-t-10**9)<=60000000));b=b[a]
 rot=Rotation.from_matrix(r)
 data={};ep={};metrics={}
 for label,base,arm in [('A_raw',raw,'A'),('H0c_raw',raw,'H0c'),('A',hist,'A'),('HDL',old,'HDL'),('H0c',old,'H0c'),('HDLc',root,'HDLc')]:
  d=base/'full'/(k+'_'+arm)
  f=pd.read_csv(d/'frames.csv');assert len(f)==m['n'] and np.array_equal(f.stamp,t)
  if label=='H0c':
   y=pd.read_csv(hist/'full'/(k+'_H0c')/'frames.csv')
   print(k,'H0c maximum replay difference (m)',np.linalg.norm(f[['x','y','z']].values-y[['x','y','z']].values,axis=1).max())
  if data:assert np.array_equal(f.points,data['A_raw'].points)
  q=f[['x','y','z']].values;err=q-p;e=np.linalg.norm(err,axis=1)
  rq=Rotation.from_quat(f[['qx','qy','qz','qw']].values)
  rel=rq[a].inv().apply(q[b]-q[a])-rot[a].inv().apply(p[b]-p[a])
  f['rpe1_m']=np.nan;f.loc[a,'rpe1_m']=np.linalg.norm(rel,axis=1)
  f['sec']=sec;f['error_m']=e;f['along_m']=err@axis;f['across_m']=err@[-axis[1],axis[0],0];f['up_m']=err[:,2]
  f['ref_x'],f['ref_y'],f['ref_z']=p.T
  f['att_deg']=np.degrees((rot.inv()*rq).magnitude())
  f['core_ms']=f.total_ms-f.load_ms;f['gap']=False;f['event']=False
  for lo,hi in m['gaps']:f.loc[(lo<=t)&(t<=hi),'gap']=True
  ep[label]=losses(t,e)
  for lo,hi in ep[label]:
   mask=(lo<=t)&(t<=hi);f.loc[mask,'event']=True
   events.append([k,label,(lo-t[0])/1e9,(hi-t[0])/1e9,int(mask.sum()),e[mask].max()])
  data[label]=f
  if label=='HDLc':f.to_csv(out/(k+'_'+label+'.csv.gz'),index=False,compression={'method':'gzip','mtime':0})
  log=d.with_suffix('.time').read_text();assert 'Exit status: 0' in log
  cpu=sum(float(re.search(name+r' time .*?:\s*([\d.]+)',log)[1]) for name in ['User','System'])
  rec=dict(direction=k,arm=label,n=len(t),pairs_1s=len(a),ate=rms(e),along=rms(f.along_m),across=rms(f.across_m),vertical=rms(f.up_m),
   rpe=rms(f.rpe1_m.dropna()),att_deg=rms(f.att_deg),events=len(ep[label]),duration=sum((y-x)/1e9 for x,y in ep[label]),
   gap_frames=f.gap.sum(),updates=f.valid.sum(),unconverged=(f.converged==0).sum() if label.startswith('HDL') else None,
   points=f.points.mean(),iterations=f['iter'].mean(),core_median=f.core_ms.median(),core_p95=f.core_ms.quantile(.95),
   rss_mib=int(re.search(r'Maximum resident set size.*?:\s*(\d+)',log)[1])/1024,process_hz=len(t)/wall(log),cpu_ms=1000*cpu/len(t),**stats(e))
  rows.append(rec);metrics[label]=rec
  for sub,mask in [('all',np.ones(len(t),bool)),('event',f.event),('outside',~f.event),('first20',f.frame<20)]:
   for field in ['points','hits','iter','core_ms','total_ms','match_ms','load_ms','filter_ms']:
    if field in f and mask.sum():rt.append(dict(direction=k,arm=label,group=sub,metric=field,n=mask.sum(),**stats(f[field][mask])))
  if base==root:
   for ext in ['.time','.log']:shutil.copy(d.with_suffix(ext),out)
  if label!='HDLc':
   ref=pd.read_csv(Path('../hdl_rt/archive')/(k+'_'+label+'.csv.gz'))
   assert np.array_equal(f.stamp,ref.stamp) and np.allclose(f.error_m,ref.error_m,rtol=0,atol=1e-10)
   assert np.allclose(f.core_ms,ref.core_ms)
  if label=='HDLc':
   z=pd.read_csv(d/'desk.csv')
   assert np.array_equal(z.stamp,t)
   z.to_csv(out/(k+'_motion.csv.gz'),index=False,compression={'method':'gzip','mtime':0})
   for mode in ['fixed','smoke']:
    src=root/mode/(k+'_HDLc')
    for a0 in [src/'desk.csv',src/'frames.csv',src.with_suffix('.log'),src.with_suffix('.time')]:
     shutil.copy(a0,out/(mode+'_'+k+'_'+a0.name))
   for name in ['speed','omega','delta_mean','delta_max','front_ms','age_ns']:
    rt.append(dict(direction=k,arm=label,group='all',metric=name,n=len(t),**stats(z[name])))
 for target,base in [('H0c','HDLc'),('HDLc','HDL'),('H0c','A')]:
  v=metrics[base];z=metrics[target]
  new=sum(not any(x<=hi and y>=lo for x,y in ep[base]) for lo,hi in ep[target])
  ni=all(z[l]<=1.05*v[l] for l in ('ate','along','rpe')) and not new and z['events']<=v['events'] and z['duration']<=v['duration']
  gain=ni and (z['along']<=.9*v['along'] or (v['duration']>0 and z['duration']<=.8*v['duration']))
  mask=~(data[target].event|data[base].event)
  time={}
  for key in [target,base]:
   tmp=data[key].core_ms[mask]
   time[key]=stats(tmp) if len(tmp) else {}
   if len(tmp):paired.append(dict(direction=k,comparison=target+' vs '+base,arm=key,n=len(tmp),**time[key]))
  common=bool(mask.any() and time[target]['median']<=.8*time[base]['median'] and time[target]['p95']<=1.05*time[base]['p95'])
  gates.append(dict(direction=k,target=target,baseline=base,noninferior=ni,gain=gain,new_events=new,paired_cost=common,cost=z['core_median']<=.8*v['core_median'] and z['core_p95']<=1.05*v['core_p95'],**{key+'_pct':100*(z[key]/v[key]-1) for key in ['ate','along','rpe','core_median','core_p95']}))
 if k=='west':
  mask=data['A'].event;assert mask.sum()==209
  for key,f in data.items():
   x=f[mask];segments.append(dict(arm=key,n=len(x),ate=rms(x.error_m),along=rms(x.along_m),max_error=x.error_m.max(),event_frames=x.event.sum(),updates=x.valid.sum()))
 ax[0,j].plot(*p[:,:2].T,'k--',label='Reference')
 for name,color in [('HDL','#b73c15'),('HDLc','#1177d0'),('A','#6963ae'),('H0c','#008577')]:
  f=data[name];ax[0,j].plot(f.x,f.y,color=color,label=name,alpha=.8)
  for i,field in enumerate(['error_m','along_m','core_ms'],1):ax[i,j].plot(sec,f[field],label=name,lw=.9,color=color)
 ax[0,j].set_title(k.title()+' / horizontal path (m)');ax[0,j].legend(ncol=2)
 ax[1,j].axhline(.5,color='grey',ls='--');ax[1,j].set_yscale('log');ax[3,j].set_yscale('log')
 for i,lab in enumerate(['North (m)','3D error (m)','Along (m)','Core (ms)']):
  ax[i,j].set_ylabel(lab);ax[i,j].set_xlabel('East (m)' if not i else 'Time (s)');ax[i,j].grid(alpha=.25)
fig.savefig('tunnels.png',dpi=155)
for path,frame in [('EXPERIMENT_RESULTS',pd.DataFrame(rows)),('RUNTIME_RESULTS',pd.DataFrame(rt)),('EVENTS',pd.DataFrame(events,columns=['direction','arm','start_s','end_s','frames','peak_m'])),('GATES',pd.DataFrame(gates))]:
 frame.to_csv(path+'.csv',index=False)
 if path=='GATES':print(frame.to_string(index=False))
pd.DataFrame(paired).to_csv('PAIRED_TIME.csv',index=False)
pd.DataFrame(segments).to_csv('WEST_EVENT.csv',index=False)
g=pd.DataFrame(gates).query("target=='H0c' and baseline=='HDLc'")
assert len(g)==2
accuracy=bool(g.noninferior.all() and g[g.direction=='west'].gain.all())
cost=bool(g.cost.all() and g.paired_cost.all())
ans=dict(verdict='PASS' if accuracy and cost else 'FAIL',system_accuracy=accuracy,cost_screen=cost,ros='NOT_RUN',orin='NOT_RUN',adaptive_contribution='NOT_TESTED',metrics=json.loads(pd.DataFrame(rows).to_json(orient='records',double_precision=14)),gates=json.loads(pd.DataFrame(gates).to_json(orient='records')))
Path('results.json').write_text(json.dumps(ans,indent=2,allow_nan=False))
