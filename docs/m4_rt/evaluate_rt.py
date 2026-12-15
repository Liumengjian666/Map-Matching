"""Offline only. No data from this evaluation enters the tracker."""
import json,re
import pandas as pd,numpy as np
from prepare_rt import root,pairs,Rotation
from evaluate import read_reference,nearest,losses
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from pathlib import Path
dst=Path('archive');dst.mkdir(exist_ok=True)
rows={};events={};runtime=[];comparisons=[]
def rms(v):return float(np.mean(v**2)**.5)
def stats(v):return dict(mean=np.mean(v),median=np.median(v),p95=np.percentile(v,95),maximum=np.max(v))
def measure(k,arm,ax):
 d=root/'full'/(k+'_'+arm)
 m=json.loads((root/k/'contract.json').read_text())
 t,p,r=read_reference(root/m['query']/'lidar_poses.csv','Boreas')
 p-=m['origin'];f=pd.read_csv(d/'frames.csv');assert np.array_equal(t,f.stamp)
 q=f[['x','y','z']].values;err=q-p;e=np.linalg.norm(err,axis=1)
 axis=m['axis'];u=err@axis;v=err@[-axis[1],axis[0],0]
 rw=Rotation.from_matrix(r);qw=Rotation.from_quat(f[['qx','qy','qz','qw']].values)
 b=nearest(t,t+10**9);a=np.flatnonzero((b>np.arange(len(t)))&(abs(t[b]-t-10**9)<=60000000));b=b[a]
 rel=qw[a].inv().apply(q[b]-q[a])-rw[a].inv().apply(p[b]-p[a])
 fail=events[k,arm]=losses(t,e);bad=np.zeros(len(t),bool);gap=bad.copy()
 for lo,hi in fail:bad|=(t>=lo)&(t<=hi)
 for lo,hi in m['gaps']:gap|=(t>=lo)&(t<=hi)
 f['elapsed_s']=(t-t[0])*1e-9;f['core_ms']=f.total_ms-f.load_ms
 f['error_m']=e;f['along_m']=u;f['across_m']=v;f['vertical_m']=err[:,2]
 f['attitude_deg']=np.degrees((rw.inv()*qw).magnitude())
 f['event']=bad;f['imu_gap']=gap
 if arm in ['Geo','Shuffle']:f=f.join(pd.read_csv(d/'selection.csv'))
 f.to_csv(dst/(d.name+'.csv.gz'),index=False,compression={'method':'gzip','mtime':0})
 log=d.with_suffix('.time').read_text()
 rss=int(re.search(r'Maximum resident set size.*?:\s*(\d+)',log)[1])/1024
 wall=re.search(r'Elapsed .*?\):\s*([\d:.]+)',log)[1].split(':')
 sec=sum(float(w)*60**i for i,w in enumerate(wall[::-1]))
 for name,mask in [('all',np.ones(len(t),bool)),('during_event',bad),('outside_event',~bad),('no_update',f.valid==0)]:
  if not np.any(mask):continue
  for metric in ['core_ms','match_ms','total_ms','load_ms','selection_ms','points','hits','iter','fine']:
   if metric in f:runtime.append(dict(direction=k,arm=arm,subset=name,n=sum(mask),metric=metric,**stats(f.loc[mask,metric])))
 rows[k,arm]=dict(direction=k,arm=arm,n=len(t),pairs_1s=len(a),ate=rms(e),rpe=rms(np.linalg.norm(rel,axis=1)),along=rms(u),across=rms(v),vertical=rms(err[:,2]),att_deg=rms(f.attitude_deg),events=len(fail),duration=sum((y-x)*1e-9 for x,y in fail),updates=int(f.valid.sum()),fine_frames=sum(f.fine>0),gap_frames=sum(gap),rss_mib=rss,process_hz=len(t)/sec,loop_hz=1000/f.total_ms.mean(),core_median=f.core_ms.median(),core_p95=f.core_ms.quantile(.95),**stats(e))
 if arm=='A':ax[0].plot(*p[:,:2].T,'k--',label='reference')
 ax[0].plot(*q[:,:2].T,label=arm);ax[1].plot(f.elapsed_s,e,label=arm);ax[2].plot(f.elapsed_s,f.valid*f.hits/f.points,label=arm)
 if arm in ['Geo','Shuffle']:ax[3].plot(f.elapsed_s,f.fine/f.points,label=arm)
def compare(k,other):
 g=rows[k,'Geo'];v=rows[k,other]
 new=sum(not any(x<=b and y>=a for a,b in events[k,other]) for x,y in events[k,'Geo'])
 n=g['ate']<=1.05*v['ate'] and g['rpe']<=1.05*v['rpe']
 gain=n and (g['ate']<=.9*v['ate'] or g['rpe']<=.9*v['rpe'] or (v['duration']>0 and g['duration']<=.8*v['duration']))
 comparisons.append(dict(direction=k,baseline=other,new_events=new,noninferior=n,gain=gain,no_added=new==0 and g['events']<=v['events'] and g['duration']<=v['duration']))
 return gain
fig,axes=plt.subplots(4,2,figsize=(13,10),constrained_layout=True)
request=False
for j,k in enumerate(pairs):
 arms=['A','H0c','Geo']
 if (root/'full'/(k+'_Shuffle')).exists():arms+=['Shuffle']
 for arm in arms:measure(k,arm,axes[:,j])
 for arm in arms:
  if arm!='Geo' and compare(k,arm) and rows[k,'Geo']['fine_frames']>0 and arm!='Shuffle':request=True
 axes[1,j].axhline(.5,ls=':',color='black')
 axes[1,j].set_yscale('symlog',linthresh=.5)
 for i,label in enumerate(['ENU horizontal (m)','Position error (m)','Updated support / input','Fine hits / input']):
  ax=axes[i,j];ax.set_title(k+'  '+label);ax.legend();ax.grid(alpha=.2);ax.set_xlabel('E (m)' if not i else 'Time (s)')
fig.savefig(dst/'tunnels.png',dpi=125)
for name,data in [('RESULTS',list(rows.values())),('RUNTIME',runtime),('COMPARISON',comparisons)]:
 pd.DataFrame(data).to_csv(dst/(name+'.csv'),index=False)
(dst/'events.json').write_text(json.dumps({k+'_'+a:x for (k,a),x in events.items()},default=int,indent=2))
if request:(root/'allow_shuffle').touch()
print(pd.DataFrame(rows.values()).to_string(index=False))
