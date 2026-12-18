from pathlib import Path
old=Path('/home/jian/m4_corridor_ws/docs/m4_corridor')
import numpy as np,pandas as pd,sys,json,gzip,re
from scipy.spatial.transform import Rotation
sys.path.insert(0,'/home/jian/m8_full_ws/docs/m8_full')
from evaluate import read_reference,nearest,losses
run=Path('../../run')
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
arms=['H0c','H1c','G0','G1']
for sign in [0,1,-1,.9,-.9]:
 for arm in (arms if abs(sign)==.9 else arms[2:]):
  p=run/f'{arm}_{sign}'
  z=pd.read_csv(p/'frames.csv',float_precision='round_trip')
  if arm.startswith('G'):
   t=pd.read_csv(p/'seed.csv',float_precision='round_trip')
   assert len(t)==607 and np.isfinite(t.values).all()
   z=pd.concat([z,t],axis=1)
  z['arm']=arm;z['shift_m']=sign;z['core_ms']=z.total_ms-z.load_ms
  for i,g in z.groupby('window'):process(g,arm,sign,i)
  log=Path(str(p)+'.time').read_text()
  rss=int(re.search(r'Maximum resident set size .*?: (\d+)',log)[1])
  wall=0.
  for v in re.search(r'Elapsed .*?: (\S+)',log)[1].split(':'):wall=60*wall+float(v)
  for k in ['core_ms','total_ms','match_ms','load_ms','probe_ms']:
   if k not in z:continue
   v=z[k]
   times.append([arm,sign,k,v.mean(),v.median(),v.quantile(.95),v.max(),rss,wall,1000/z.total_ms.mean(),len(z)/wall])
f=pd.concat(frames,ignore_index=True)
a=pd.DataFrame(windows,columns='arm shift_m window scans pairs last_pairs max_last_abs eligible success axial_rmse ATE events duration updates'.split())
assert len(a)==168 and a.groupby('window').last_pairs.nunique().max()==1
a.to_csv('OUTCOMES.csv',index=False)
pd.DataFrame(eventlog,columns='arm shift_m window start_ns end_ns'.split()).to_csv('EVENTS.csv',index=False)
pd.DataFrame(times,columns='arm shift_m metric mean median p95 maximum RSS_KiB wall_s active_hz process_hz'.split()).to_csv('RUNTIME_RESULTS.csv',index=False)
f.to_csv('TRAJECTORIES.csv.gz',index=False)
assert len(f)==8498 and a.eligible.all() and a.pairs.sum()==445*14
assert np.isfinite(f[['px','py','pz','mx','my','mz','x','y','z','qx','qy','qz','qw']]).all().all()
for shift in ["0.9","-0.9"]:
 new=np.loadtxt(run/("H0c_"+shift)/"states")
 ref=np.loadtxt(old.parent.parent/"run/H0c_0/states")
 assert np.array_equal(new[:,:-3],ref[:,:-3])
 assert np.allclose(new[:,-3:]-new[:,5:8],float(shift)*axis,rtol=0,atol=1e-5)
hist=pd.read_csv(old/'TRAJECTORIES.csv.gz',float_precision='round_trip')
f=pd.concat([f,hist],ignore_index=True)
a=pd.concat([a,pd.read_csv(old/'OUTCOMES.csv')],ignore_index=True)
a.to_csv('PAIRED.csv',index=False)
first=f.groupby(['arm','window','shift_m']).head(1)
for k in ['px','py','pz','peak','odd','even','common','guided','dx','dy']:
 assert first[first.arm.isin(arms)].groupby(['window','shift_m'])[k].nunique().max()==1
for k in ['stamp','points','imu','ref_dt_ms']:
 assert f.groupby(['window','shift_m','frame'])[k].nunique().max()==1
first[first.arm.isin(['G0','G1'])].merge(a,on=['window','arm','shift_m']).to_csv('FIRST_FRAME.csv',index=False)
rows=[]
for arm in ['A']+arms:
 for key,signs in [('zero',[0]),('plus',[1]),('minus',[-1]),('both',[1,-1]),('p09',[.9]),('m09',[-.9]),('both09',[.9,-.9])]:
  if arm=='A' and key.endswith('09'):continue
  g=f[(f.arm==arm)&f.shift_m.isin(signs)]
  u=a[(a.arm==arm)&a.shift_m.isin(signs)]
  e=g.error.dropna()
  rows.append([arm,key,len(g),len(e),len(u),u.eligible.sum(),u.success.sum(),u.success.mean(),rms(g.axial),rms(g.lateral),rms(e),rms(g.rpe),rms(g.angle),e.mean(),e.median(),e.quantile(.95),e.max(),u.events.sum(),u.duration.sum(),g.valid.sum(),g.points.mean(),g.hits.mean(),g['iter'].mean(),g.core_ms.median(),g.core_ms.quantile(.95)])
d=pd.DataFrame(rows,columns='arm side scans pairs windows eligible success fraction axial lateral ATE RPE angle_deg mean median p95 maximum events duration updates points hits iterations core_ms core_p95'.split()).set_index(['arm','side'])
d.to_csv('EXPERIMENT_RESULTS.csv')
ev=a.pivot(index=['window','shift_m'],columns='arm',values='events')
checks={}
for arm,base in [('G1','H0c'),('G1','H1c'),('G0','H0c'),('G1','G0')]:
 q=d.loc[arm];b=d.loc[base];r={}
 r['normal']=q.loc['zero','ATE']<=1.05*b.loc['zero','ATE']
 r['events']=(ev[arm]<=ev[base]).all()
 for side in ['zero','both','both09']:
  for k in ['core_ms','core_p95']:r[side+k]=q.loc[side,k]<=1.20*b.loc[side,k]
 for side in ['both','both09']:
  r[side+'axis']=q.loc[side,'axial']<=.90*b.loc[side,'axial']
  r[side+'count']=q.loc[side,'success']>=b.loc[side,'success']
  if base=='H1c':
   r[side+'min']=q.loc[side,'success']>=22
   r[side+'gain']=q.loc[side,'fraction']>=b.loc[side,'fraction']+.2
   r[side+'signs']=all(q.loc[k,'success']>=b.loc[k,'success'] for k in (['plus','minus'] if side=='both' else ['p09','m09']))
 checks[arm+'_'+base]=r
guided=first[first.arm.isin(['G0','G1'])].copy()
guided['amp']=guided.shift_m.abs()
counts=guided.groupby(['arm','amp']).guided.sum()
exposed=(counts[counts.index.get_level_values(1)>0]>=20).all()
passed=all(all(checks['G1_'+k].values()) for k in ['H0c','H1c'])
independent=all(v for k,v in checks['G1_G0'].items() if k.endswith(('axis','count')))
verdict='BLOCKED' if not exposed else ('FAIL' if not passed else ('PASS' if independent else 'GUIDANCE_ONLY'))
summary=dict(verdict=verdict,checks=checks,exposed=exposed,first=counts.reset_index().to_dict('records'),guidance=passed,multiscale=independent,scans=8498,tracks=168,metrics=json.loads(d.reset_index().to_json(orient='records')),ROS1='NOT_RUN',Orin='NOT_RUN')
Path('results.json').write_text(json.dumps(summary,indent=2,default=bool)+'\n')
print(d[['success','axial','ATE','RPE','events','core_ms','core_p95']].round(5).to_string())
print(counts,verdict)
print({k:[j for j,v in u.items() if not v] for k,u in checks.items()})
with gzip.open('RECEIPTS.txt.gz','wb') as out:
 for folder in sorted(run.glob('*_*')):
  if folder.is_dir():
   for name in ['states','receipt','stats','zero']:
    p=folder/name
    if p.exists():out.write(str(p).encode()+b'\n'+p.read_bytes()+b'\n')
  elif folder.suffix in ['.log','.time']:out.write(str(folder).encode()+b'\n'+folder.read_bytes()+b'\n')
