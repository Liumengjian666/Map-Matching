from pathlib import Path
import numpy as np,pandas as pd,sys,json,gzip,re
from scipy.spatial.transform import Rotation
sys.path.insert(0,'/home/jian/m8_full_ws/docs/m8_full')
from evaluate import read_reference,nearest,losses
run=Path('../../run')
arms=['A','H0c','H1c']
w=pd.read_csv('WINDOWS.csv')
axis=np.r_[w.dx[0],w.dy[0],0.]
rt,pos,rot=read_reference(Path.home()/'p64_r3_q11_r5_ws/run/assets/official_corridor_day.txt','FusionPortable')
frames=[];times=[];windows=[];eventlog=[]
def rms(x):return np.sqrt(np.nanmean(x*x))
def process(g,arm,sign,i):
 t=g.stamp.values
 g=g.copy().reset_index(drop=True)
 g['s']=(t-w.stamp.iloc[i])*1e-9
 ids=nearest(rt,t)
 ok=abs(rt[ids]-t)<=5000000
 err=g[['x','y','z']].values-pos[ids]
 err[~ok]=np.nan
 g['ref_dt_ms']=(rt[ids]-t)*1e-6
 g['axial']=err@axis
 g['error']=np.linalg.norm(err,axis=1)
 g['lateral']=np.linalg.norm(err-np.outer(g.axial,axis),axis=1)
 R=Rotation.from_quat(g[['qx','qy','qz','qw']].values).as_matrix()
 g['angle']=np.where(ok,np.degrees(Rotation.from_matrix(rot[ids].transpose(0,2,1)@R).magnitude()),np.nan)
 valid=np.flatnonzero(ok)
 g['rpe']=np.nan
 if len(valid):
  j=valid[nearest(t[valid],t[valid]+10**9)]
  k=(j>valid)&(abs(t[j]-t[valid]-10**9)<=60000000)
  l,j=valid[k],j[k]
  def motion(p,r):return np.einsum('nji,nj->ni',r[l],p[j]-p[l])
  g.loc[l,'rpe']=np.linalg.norm(motion(g[['x','y','z']].values,R)-motion(pos[ids],rot[ids]),axis=1)
 events=losses(t[ok],g.error.values[ok])
 for start,end in events:eventlog.append([arm,sign,i,start,end])
 tail=g.axial[(g.s>=4)&(g.s<5)].dropna().abs()
 windows.append([arm,sign,i,len(g),ok.sum(),len(tail),tail.max(),len(tail)>=3,int(len(tail)>=3 and tail.max()<=.20),rms(g.axial.values),rms(g.error.values),len(events),sum((y-x)*1e-9 for x,y in events),int(g.valid.sum())])
 frames.append(g)
for sign in [0,1,-1]:
 for arm in arms:
  p=run/f'{arm}_{sign}'
  z=pd.read_csv(p/'frames.csv',float_precision='round_trip')
  z['arm']=arm;z['shift_m']=sign;z['core_ms']=z.total_ms-z.load_ms
  for i,g in z.groupby('window'):process(g,arm,sign,i)
  log=Path(str(p)+'.time').read_text()
  rss=int(re.search(r'Maximum resident set size .*?: (\d+)',log)[1])
  wall=0.
  for v in re.search(r'Elapsed .*?: (\S+)',log)[1].split(':'):wall=60*wall+float(v)
  for k in ['core_ms','total_ms','match_ms','load_ms']:
   v=z[k]
   times.append([arm,sign,k,v.mean(),v.median(),v.quantile(.95),v.max(),rss,wall,1000/z.total_ms.mean(),len(z)/wall])
f=pd.concat(frames,ignore_index=True)
a=pd.DataFrame(windows,columns='arm shift_m window scans pairs last_pairs max_last_abs eligible success axial_rmse ATE events duration updates'.split())
assert len(a)==108 and a.groupby('window').last_pairs.nunique().max()==1
a.to_csv('OUTCOMES.csv',index=False)
pd.DataFrame(eventlog,columns='arm shift_m window start_ns end_ns'.split()).to_csv('EVENTS.csv',index=False)
pd.DataFrame(times,columns='arm shift_m metric mean median p95 maximum RSS_KiB wall_s active_hz process_hz'.split()).to_csv('RUNTIME_RESULTS.csv',index=False)
f.to_csv('TRAJECTORIES.csv.gz',index=False)
rows=[]
for arm in arms:
 for key,signs in [('zero',[0]),('plus',[1]),('minus',[-1]),('both',[1,-1])]:
  g=f[(f.arm==arm)&f.shift_m.isin(signs)]
  u=a[(a.arm==arm)&a.shift_m.isin(signs)]
  e=g.error.dropna()
  rows.append([arm,key,len(g),len(e),len(u),u.eligible.sum(),u.success.sum(),u.success.mean(),rms(g.axial),rms(g.lateral),rms(e),rms(g.rpe),rms(g.angle),e.mean(),e.median(),e.quantile(.95),e.max(),u.events.sum(),u.duration.sum(),g.valid.sum(),g.points.mean(),g.hits.mean(),g['iter'].mean(),g.core_ms.median(),g.core_ms.quantile(.95)])
d=pd.DataFrame(rows,columns='arm side scans pairs windows eligible success fraction axial lateral ATE RPE angle_deg mean median p95 maximum events duration updates points hits iterations core_ms core_p95'.split()).set_index(['arm','side'])
d.to_csv('EXPERIMENT_RESULTS.csv')
checks={}
for arm in arms[:2]:
 def s(x,y):return d.loc[(x,y)]
 target=s('H1c','both');base=s(arm,'both')
 ev=a.pivot(index=['window','shift_m'],columns='arm',values='events')
 checks[arm]=dict(gain=target.fraction>=base.fraction+.20,side=all(s('H1c',i).fraction>=s(arm,i).fraction for i in ['plus','minus']),axis=target.axial<=.90*base.axial,normal=s('H1c','zero').ATE<=1.05*s(arm,'zero').ATE,events=(ev.H1c<=ev[arm]).all())
verdict='BLOCKED' if d.eligible.min()<8 else ('PASS' if all(all(v.values()) for v in checks.values()) else 'FAIL')
Path('results.json').write_text(json.dumps(dict(verdict=verdict,gates=checks,metrics=json.loads(d.reset_index().to_json(orient='records')),ROS1='NOT_RUN',Orin='NOT_RUN'),indent=2,default=bool)+'\n')
print(d.round(4).to_string(),checks,verdict,sep='\n')
with gzip.open('RECEIPTS.txt.gz','wb') as out:
 for folder in sorted(run.glob('*_*')):
  if folder.is_dir():
   for name in ['states','receipt','stats','zero']:
    p=folder/name
    if p.exists():out.write(str(p).encode()+b'\n'+p.read_bytes()+b'\n')
  elif folder.suffix in ['.log','.time']:out.write(str(folder).encode()+b'\n'+folder.read_bytes()+b'\n')
