from pathlib import Path
import sys,re,json,hashlib
import numpy as np,pandas as pd
from scipy.spatial.transform import Rotation,Slerp
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
sys.path.insert(0,'/home/jian/m8_full_ws/docs/m8_full')
from evaluate import read_reference,nearest,losses
P=Path('/home/jian')
out=Path(__file__).resolve().parent
run=out.parents[1]/'run'
root=P/'m8_supplement_ws/run'
data=dict(Boreas=Path('/media/jian/HIKVISION/M8_Boreas_Full/replay'),FusionPortable=P/'m8_full_ws/run/fp_complete',Slippage=root/'iilabs_v2/full')
for name in ['east','west','turn']:data[name]=P/'p64_r3_q11_r5_t11_ws/run/assets'/name/'full'
def truth(ds,t):
 if ds in ('Boreas','FusionPortable'):
  path=root/'asset_probes/boreas-2021-04-08-12-44_lidar_poses.csv' if ds=='Boreas' else P/'p64_r3_q11_r5_ws/run/assets/official_corridor_day.txt'
  rt,p,r=read_reference(path,ds);ix=nearest(rt,t)
  return abs(rt[ix]-t)<=(0 if ds=='Boreas' else 5000000),p[ix],r[ix]
 if ds=='Slippage':
  z=np.load(root/'iilabs_v2/offline_reference.npz');rt=z['stamps'];i=np.searchsorted(rt,t)
  assert min(i)>0 and max(i)<len(rt) and max(rt[i]-rt[i-1])<=20000000
  x=(rt-rt[0])*1e-9;y=(t-rt[0])*1e-9
  T=np.tile(np.eye(4),(len(t),1,1))
  T[:,:3,3]=np.array([np.interp(y,x,c) for c in z['p'].T]).T
  T[:,:3,:3]=Slerp(x,Rotation.from_quat(z['q']))(y).as_matrix()
  T=z['map_world']@T@z['base_lidar']
 else:
  a=np.loadtxt(data[ds].parent/'reference.tsv')
  assert np.array_equal(np.loadtxt(data[ds].parent/'reference.tsv',usecols=0,dtype=np.int64),t)
  T=a[:,2:].reshape(-1,4,4)
 return np.ones(len(t),bool),T[:,:3,3],T[:,:3,:3]
def rms(v):return np.sqrt(np.mean(v*v))
rows=[];timings=[];maps=[];traces=[];events=[]
for ds,src in data.items():
 t=np.loadtxt(src/'scans.tsv',usecols=0,dtype=np.int64)
 good,p,r=truth(ds,t)
 assert good.sum()==dict(Boreas=8866,FusionPortable=4404,Slippage=910,east=169,west=389,turn=119)[ds]
 mapfile={'Boreas':src/'map.pcd','FusionPortable':P/'p64_r3_q11_r5_ws/run/corridor_complete/ndt_map_v015.pcd'}.get(ds,P/'p64_r3_q11_r5_t13_ws/run/iilabs_map/map.pcd')
 raw=mapfile.read_bytes()
 size=int(re.search(b'POINTS (\\d+)',raw)[1])
 sha=hashlib.sha256(raw).hexdigest()
 del raw
 for arm in 'ABCD':
  f=run/ds/arm
  log=Path(str(f)+'.time.txt')
  if not log.exists() or 'Exit status: 0' not in log.read_text(): continue
  s=log.read_text();wall=0.
  for i in re.search(r'Elapsed .*?: (\S+)',s)[1].split(':'):wall=60*wall+float(i)
  rss=int(re.search(r'Maximum resident set size .*?: (\d+)',s)[1])
  a,b,c=[pd.read_csv(f/(k+'.csv')) for k in ['trajectory','layers','t11_paths']]
  for x in a,b,c:assert np.array_equal(t,x.stamp_ns)
  assert (a.updates==b.updates).all() and max(a.updates)<=1
  state=a.filter(regex='^state[0-3][0-3]$').values.reshape(-1,4,4)
  pos=state[:,:3,3];rot=state[:,:3,:3]
  e=np.linalg.norm(pos-p,axis=1);e[~good]=np.nan
  valid=np.flatnonzero(good);j=valid[nearest(t[valid],t[valid]+10**9)]
  ok=(j>valid)&(abs(t[j]-t[valid]-10**9)<=60000000)
  i,j=valid[ok],j[ok]
  def motion(x,R):return np.einsum('nji,nj->ni',R[i],x[j]-x[i])
  rpe=np.linalg.norm(motion(pos,rot)-motion(p,r),axis=1)
  loss=losses(t[good],e[good])
  for l,h in loss:events.append([ds,arm,(l-t[0])/1e9,(h-t[0])/1e9])
  total=a.total_s*1000;core=total-c.load_ms
  b['t']=(t-t[0])*1e-9;b['dataset']=ds;b['arm']=arm;b['ape']=e;b['core_ms']=core;b['total_ms']=total
  b['rpe']=np.nan;b.loc[i,'rpe']=rpe
  b['effective']=np.where(b.decision=='FINE',b.n05,np.where(b.decision=='COARSE',b.n1,0))
  traces.append(pd.concat([b,a.filter(regex='^state|^pred|^ndt')],axis=1))
  rows.append(dict(dataset=ds,arm=arm,frames=len(t),pairs=sum(good),ATE=rms(e[good]),RPE=rms(rpe),RPE_pairs=len(i),p95=np.nanpercentile(e,95),maximum=np.nanmax(e),events=len(loss),duration=sum(h-l for l,h in loss)/1e9,updates=sum(a.updates),input=b.input.mean(),effective=b.effective.mean(),coarse_iter=b.i1[b.i1>=0].mean(),fine_iter=b.i05[b.i05>=0].mean(),delta_m=b.delta_m[b.delta_m>=0].mean(),fine_used=sum(b.decision=='FINE'),core_ms=core.median(),p95_ms=core.quantile(.95),Hz=len(t)/wall,RSS_KiB=rss))
  for key,v in [('core',core),('e2e',total),('registration_and_update',b.correct_ms),('load',c.load_ms)]:
   timings.append([ds,arm,key,v.mean(),v.median(),v.quantile(.95),v.max(),rss,wall,len(t)/wall])
  m=pd.read_csv(f/'map6.csv');m['dataset']=ds;m['arm']=arm;m['points']=size;m['sha256']=sha;m['invalid_ratio']=1-m.legal/m.occupied;m['legal_point_fraction']=m.points_in_legal/size
  m['load_ms']=pd.read_csv(f/'t11_index_memory.csv').set_index('stage').loc['pcd_ms','rss_kib']
  maps.append(m)
if not rows:sys.exit('no complete runs')
scores=pd.DataFrame(rows);scores.to_csv(out/'FULL_LOCALIZATION_RESULTS.csv',index=False)
pd.concat(maps).to_csv(out/'MAP_SCALE_RECEIPT.csv',index=False)
pd.DataFrame(timings,columns='dataset arm metric mean_ms median_ms p95_ms max_ms rss_KiB wall_s hz'.split()).to_csv(out/'RUNTIME_RESULTS.csv',index=False)
pd.DataFrame(events,columns='dataset arm start_s end_s'.split()).to_csv(out/'events.csv',index=False)
allf=pd.concat(traces,ignore_index=True)
allf.to_csv(out/'FRAMEWISE_SCALE_RESULTS.csv.gz',index=False)
print(scores.to_string(index=False))
for mode in ['trajectory','support','delta','cost','late']:
 groups=list(allf.groupby('dataset'))
 fig,axs=plt.subplots(2,3,figsize=(16,8),squeeze=False)
 if mode=='late':
  fig,ax=plt.subplots(figsize=(11,4));axs=np.array([ax]);groups=[('Boreas',allf[allf.dataset=='Boreas'])]
 for ax,(ds,z) in zip(axs.flat,groups):
  for name,x in z.groupby('arm'):
   if mode=='trajectory':
    ax.plot(x.state03,x.state13,label=name,lw=1);ax.axis('equal');ax.set(xlabel='X (m)',ylabel='Y (m)')
   elif mode=='support':
    ax.plot(x.t,x.effective/x.input,label=name,lw=.7);ax.set(xlabel='Time (s)',ylabel='Accepted endpoint fraction')
   elif mode=='delta':
    if (x.delta_m>=0).any():ax.plot(x.t,x.delta_m.where(x.delta_m>=0),label=name,lw=.7)
    ax.set(xlabel='Time (s)',ylabel='Coarse to fine shift (m)')
   elif mode=='late':
    w=x[x.t>=908];ax.plot(w.t,w.ape,label=name);ax.set(xlabel='Time (s)',ylabel='Position error (m)')
   else:
    ax.scatter(x.core_ms.median(),rms(x.ape.dropna()),label=name);ax.set(xlabel='Core median (ms)',ylabel='ATE (m)')
  ax.set_title(ds);ax.grid(alpha=.25)
  if ax.get_legend_handles_labels()[0]:ax.legend()
 fig.tight_layout();fig.savefig(out/(mode+'.png'),dpi=130);plt.close('all')
allf[(allf.dataset=='Boreas')&(allf.t>=908)].groupby('arm').agg({'ape':['count',rms,'max'],'n1':'mean','n05':'mean','delta_m':'median','updates':'sum'}).to_csv(out/'late.csv')
def summary(x):
 return pd.Series(dict(frames=len(x),ATE=rms(x.ape.dropna()),RPE=rms(x.rpe.dropna()),core_median=x.core_ms.median(),core_p95=x.core_ms.quantile(.95),fine_used=sum(x.decision=='FINE'),attempts=sum(x.i05>=0),updates=x.updates.sum(),mean_fine_support=x.n05[x.n05>=0].mean(),mean_coarse_support=x.n1[x.n1>=0].mean()))
omni=allf[allf.dataset.isin(['east','west','turn'])].groupby('arm').apply(summary)
omni.to_csv(out/'OMNI.csv')
allf.groupby(['dataset','arm','decision']).apply(summary).to_csv(out/'by_decision.csv')
focus=allf[(allf.dataset=='Boreas') & (allf.t>=908)]
focus.groupby('arm').apply(summary).to_csv(out/'late.csv')
fig,axs=plt.subplots(2,2,figsize=(12,8))
for name,x in allf[allf.dataset=='Boreas'].groupby('arm'):
 ax=axs[0,0];ax.plot(x.t,x.ape,label=name);ax.set_yscale('log');ax.set_ylabel('Absolute position error (m)')
 ax=axs[0,1];ax.plot(x.t,x.effective/x.input,label=name,alpha=.7);ax.set_ylabel('Accepted endpoint fraction')
 if name!='B':
  ax=axs[1,0];ax.plot(x.state03,x.state13,label=name);ax.set(xlabel='X (m)',ylabel='Y (m)')
  ax=axs[1,1];x=x[x.t>=908];ax.plot(x.t,x.ape,label=name);ax.set_ylabel('Late position error (m)')
for ax in axs.flat:
 ax.legend();ax.grid(alpha=.25)
 if not ax.get_xlabel():ax.set_xlabel('Time (s)')
fig.tight_layout();fig.savefig(out/'boreas.png',dpi=140)
replay=run/'Boreas/interrupted_B'
if replay.exists():
 f=pd.read_csv(replay/'layers.csv')
 f.to_csv(out/'interruption.csv.gz',index=False)
print(omni)
