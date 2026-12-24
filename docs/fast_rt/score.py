from pathlib import Path
import numpy as np,pandas as pd,json,sys,re,shutil
from scipy.spatial.transform import Rotation as R
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
sys.path.insert(0,'../hdl_rt')
from evaluate import nearest,losses,read_reference
out=Path('archive');out.mkdir(exist_ok=True)
rows=[];times=[];events=[];gates=[];runtime=[]
def rms(x):return float(np.mean(x**2)**.5)
def matrix(df,label):return df[[label+str(i) for i in range(16)]].values.reshape(-1,4,4)
def interp(t,pos,rot,q):
 b=t.searchsorted(q).clip(1,len(t)-1);a=b-1
 dt=t[b]-t[a];f=(q-t[a])/dt
 ok=(f>=0)&(f<=1)&(dt<=200000000)
 f=f.clip(0,1)[:,None]
 return pos[a]+(pos[b]-pos[a])*f,rot[a]*R.from_rotvec((rot[a].inv()*rot[b]).as_rotvec()*f),ok
def stats(x):return dict(mean=x.mean(),median=np.median(x),p95=np.percentile(x,95),maximum=x.max())
def evaluate(k,arm,mask,p,q,truth,t,ori,axis,comparison):
 err=q-p;e=np.linalg.norm(err,axis=1);e[~mask]=np.nan
 along=err@axis;across=err@[-axis[1],axis[0],0]
 b=nearest(t,t+10**9);a=np.flatnonzero(mask&mask[b]&(b>np.arange(len(t)))&(abs(t[b]-t-10**9)<=60_000_000));b=b[a]
 rel=ori[a].inv().apply(q[b]-q[a])-truth[a].inv().apply(p[b]-p[a])
 seg=losses(t,e)
 for lo,hi in seg:
  m=(t>=lo)&(t<=hi);events.append([k,arm,comparison,(lo-t[0])/1e9,(hi-t[0])/1e9,m.sum(),e[m].max()])
 rec=dict(direction=k,arm=arm,scope=comparison,n=int(mask.sum()),rpe_pairs=len(a),ate=rms(e[mask]),along=rms(along[mask]),across=rms(across[mask]),vertical=rms(err[mask,2]),att_deg=rms(np.degrees((truth[mask].inv()*ori[mask]).magnitude())),rpe=rms(np.linalg.norm(rel,axis=1)),events=len(seg),duration=sum((b-a)*1e-9 for a,b in seg),**stats(e[mask]))
 rows.append(rec)
 return rec,seg,e,along
fig,axes=plt.subplots(4,2,figsize=(14,12),constrained_layout=True)
for col,k in enumerate(['east','west']):
 d=Path.home()/'m4_deskew_ws/run'/k;meta=json.loads((d/'contract.json').read_text())
 t,p,rot=read_reference(d.parent/meta['query']/'lidar_poses.csv','Boreas');p-=meta['origin'];truth=R.from_matrix(rot);axis=np.asarray(meta['axis'])
 root=Path('../../run/full');f=pd.read_csv(root/k/'frames.csv');icp=pd.read_csv(root/k/'fixes.csv')
 assert np.array_equal(t,f.mid) and np.array_equal(f.i,np.arange(len(t))) and len(t)==meta['n']
 assert np.isfinite(f.values).all() and np.isfinite(icp.values).all() and icp.accepted.iloc[0]==1
 assert (icp.accepted==(icp.fitness>.95)).all() and (icp.start.values[1:]>=icp.finish.values[:-1]+2-1e-6).all()
 good=icp[icp.accepted==1].set_index('i');valid=f.localized.values.astype(bool)
 assert (good.loc[f.fix_i[valid],'finish'].values<=f.elapsed.values[valid]).all()
 o=matrix(f,'o');m=matrix(f,'m')
 assert np.allclose(m[valid],matrix(good.loc[f.fix_i[valid]],'m'))
 ids=np.flatnonzero(f.n>0);assert np.array_equal(ids,np.arange(2,len(t)))
 end=f.end.values
 pos,ori,mask=interp(end[ids],o[ids,:3,3],R.from_matrix(o[ids,:3,:3]),t)
 mask &=valid
 rm=R.from_matrix(m[:,:3,:3]);q=rm.apply(pos)+m[:,:3,3];ori=rm*ori
 sec=(t-t[0])/1e9;frames=pd.DataFrame(dict(mid=t,end=end,valid=mask,localized=valid,age_ms=f.imu_age_ms,fix_i=f.fix_i))
 ep,er,ok=interp(t,p,truth,end)
 final=m@o
 qt=final[:,:3,3];rt=rm*R.from_matrix(o[:, :3,:3]+np.eye(3)[None,:,:]*(f.n.values==0)[:,None,None])
 _,_,ee,_=evaluate(k,'FAST',ok&valid,ep,qt,er,end,rt,axis,'end_check')
 frames['end_error_m']=ee
 for name,values in [('end_',qt),('mid_',q),('ref_',p)]:
  for a,x in zip('xyz',values.T):frames[name+a]=x if name=='ref_' else np.where(mask if name=='mid_' else valid,x,np.nan)
 for a,x in zip('xyzw',ori.as_quat().T):frames['q'+a]=np.where(mask,x,np.nan)
 axes[0,col].plot(p[:,0],p[:,1],'k--',label='Reference')
 results={}
 for key,color in [('HDL','#984b0d'),('A','#8158b3'),('FAST','#c82854'),('H0c','#008477')]:
  if key=='FAST':x,rx=q,ori
  else:
   base=pd.read_csv('../hdl_rt/archive/'+k+'_'+key+'.csv.gz');assert np.array_equal(t,base.stamp)
   x=base[['x','y','z']].values;rx=R.from_quat(base[['qx','qy','qz','qw']].values)
   evaluate(k,key,np.ones(len(t),bool),p,x,truth,t,rx,axis,'original')
  rec,loss,e,u=evaluate(k,key,mask,p,x,truth,t,rx,axis,'common')
  results[key]=(rec,loss);frames[key+'_m']=e;frames[key+'_along']=np.where(mask,u,np.nan)
  axes[0,col].plot(*x[mask,:2].T,label=key,color=color,lw=1)
  axes[1,col].plot(sec,e,color=color,lw=.9)
  axes[2,col].plot(sec[mask],u[mask],color=color,lw=.9)
 for key in ['H0c','A','HDL']:
  z,seg=results[key];v,base=results['FAST']
  new=sum(not any(a<=hi and b>=lo for lo,hi in base) for a,b in seg)
  ni=z['ate']<=1.05*v['ate'] and z['rpe']<=1.05*v['rpe'] and not new and len(seg)<=len(base) and z['duration']<=v['duration']
  gain=ni and (z['ate']<=.9*v['ate'] or z['rpe']<=.9*v['rpe'] or (v['duration']>0 and z['duration']<=.8*v['duration']))
  gates.append(dict(direction=k,arm=key,new=new,ni=bool(ni),gain=bool(gain),**{s+'_pct':100*(z[s]/v[s]-1) for s in ['ate','along','rpe']}))
 frames.to_csv(out/(k+'.csv.gz'),index=False,compression={'method':'gzip','mtime':0})
 axes[0,col].legend(ncol=3);axes[0,col].set_title(k.title()+' / horizontal trajectory (m)')
 axes[1,col].set_yscale('log');axes[1,col].axhline(.5,color='k',ls=':')
 axes[3,col].plot(sec,f.delay_ms,label='Scan delay (ms)',color='#675098')
 axes[3,col].scatter(icp.finish,icp.ms,c=np.where(icp.accepted,'#008477','#c82854'),s=8,label='ICP (green accepted)')
 axes[3,col].legend()
 for i,title in enumerate(['North (m)','3D error (m)','Along (m)','Time (ms)']):
  axes[i,col].set_ylabel(title);axes[i,col].set_xlabel('East (m)' if not i else 'Time (s)');axes[i,col].grid(alpha=.25)
 for df,fields in [(f,['raw','kept','down','used','tree','queue_ms','delay_ms','io_ms','local_ms','active_ms','imu_age_ms']),(icp,['ms','fitness','map_points'])]:
  for field in fields:times.append(dict(direction=k,metric=field,n=len(df),**stats(df[field])))
 text=(root/(k+'.time')).read_text();assert 'Exit status: 0' in text
 cpu=sum(float(re.search(name+r' time .*?:\s*([\d.]+)',text)[1]) for name in ['User','System'])
 wall=sum(float(v)*60**i for i,v in enumerate(re.search(r'Elapsed .*?\):\s*([\d:.]+)',text)[1].split(':')[::-1]))
 span=f.elapsed.iloc[-1]
 runtime.append(dict(direction=k,n=len(f),native=int(len(ids)),localized=int(valid.sum()),matched=int(mask.sum()),first=int(np.flatnonzero(valid)[0]),held=int((f.imu==0).sum()),fixes=len(icp),accepted=int(icp.accepted.sum()),applied=int(f.fix_i[valid].nunique()),imu_samples=int(f.imu.sum()),cpu_s=cpu,cpu_ms=cpu*1000/len(f),process_s=wall,wall_hz=len(t)/wall,feed_hz=(len(t)-1)/(sec[-1]),out_hz=valid.sum()/span,fix_hz=icp.accepted.sum()/span,rss_mib=int(re.search(r'Maximum resident set size.*?:\s*(\d+)',text)[1])/1024))
fig.savefig('tunnels.png',dpi=140)
for name,table in [('EXPERIMENT_RESULTS',rows),('RUNTIME_RESULTS',runtime),('TIMING',times),('GATES',gates)]:
 pd.DataFrame(table).to_csv(name+'.csv',index=False)
pd.DataFrame(events,columns=['direction','arm','scope','start_s','end_s','n','max_m']).to_csv('EVENTS.csv',index=False)
g=[row for row in gates if row['arm']=='H0c']
Path('results.json').write_text(json.dumps(dict(common_accuracy=all(x['ni'] for x in g) and any(x['gain'] for x in g),cost='BLOCKED_DIFFERENT_TIMING_BOUNDARIES',ros='NOT_RUN',orin='NOT_RUN',rows=rows,gates=gates,runtime=runtime),indent=2,allow_nan=False,default=float))
