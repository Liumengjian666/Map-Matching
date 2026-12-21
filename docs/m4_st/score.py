import sys,json,gzip,re
from pathlib import Path
import numpy as np,pandas as pd
from scipy.spatial.transform import Rotation
h=Path.home();root=Path('../../run').resolve()
sys.path.insert(0,str(h/'m4_handoff_ws/docs/m4_state_handoff'))
import continuous_evaluate as sh
sys.path.pop(0);sys.modules.pop('evaluate')
sys.path.insert(0,str(h/'m8_full_ws/docs/m8_full'))
from evaluate import read_reference,nearest,losses
mode=sys.argv[1];short=mode=='short'
assert (root/(mode+'.ok')).exists()
rt=h/'m3_tangent_rt_ws';t=rt/'docs/m3_tangent_rt'
dst=Path(mode);dst.mkdir(exist_ok=True)
rows=[];times=[];checks={};events=[];fixed=[]
def rms(x):return float(np.sqrt(np.mean(x**2)))
for k in ['shield','east','west']:
 shield=k=='shield';folder=root/mode/k
 a=pd.read_csv(folder/'wp.csv')
 fixedx=pd.read_csv(root/'fixed'/k/'wp.csv')
 fixedx['scene']=k
 if shield:
  src=h/'m4_handoff_ws/docs/m4_state_handoff';d=h/'shield1_mechanism_ws/docs/shield1_mechanism'
  m=json.load(open(d/'FROZEN_REFERENCE_TRANSFORM.json'))
  R=np.array(m['rotation']);axis=pd.read_csv(d/'FROZEN_MAP_RECEIPT.csv').iloc[0][['axis_x','axis_y','axis_z']].to_numpy(float);axis=R@(axis/np.linalg.norm(axis))
  ref=pd.read_csv(src/'FROZEN_REFERENCE_PAIRS.csv').set_index('stamp_ns')
  fixedx['frame']=[0,40,80,119,159,199]
  new=pd.read_csv(folder/'F.csv')
  fixedx['stamp']=new.stamp_ns.iloc[fixedx.frame].values
  fixedx['error']=np.linalg.norm(fixedx[['tx','ty','tz']].values@R.T+m['translation']-ref.reindex(fixedx.stamp)[['ref_x','ref_y','ref_z']].values,axis=1)
  a['it']=a.it.diff().fillna(a.it.iloc[0])
 else:
  meta=json.load(open(rt/'run'/k/'contract.json'));axis=np.array(meta['axis'])
  stamp,xyz,rot=read_reference(rt/'run'/meta['query']/'lidar_poses.csv','Boreas')
  xyz-=meta['origin']
  fixedx['frame']=[0,len(stamp)//2,len(stamp)-1]
  fixedx['stamp']=stamp[fixedx.frame]
  fixedx['error']=np.linalg.norm(fixedx[['tx','ty','tz']].values-xyz[fixedx.frame],axis=1)
  new=pd.read_csv(folder/'frames.csv')
 fixed.append(fixedx)
 base='F' if shield else 'Off'
 for arm in ['F','Off','S']:
  if arm=='S':x=new.copy()
  elif shield:x=pd.read_csv(h/('m4_tangent_ws/docs/m4_tangent/archive/'+arm+'.csv.gz'))
  else:x=pd.read_csv(t/('archive/'+k+'_'+arm+'.csv.gz'))
  x=x.iloc[:len(new)].copy()
  if shield:
   ts=x.stamp_ns.values;idx=np.flatnonzero(np.isin(ts,ref.index));p=ref.loc[ts[idx],['ref_x','ref_y','ref_z']].values
   q=x[['x','y','z']].values[idx]@R.T+m['translation']
   l,j=sh.old.rel_pairs(p,10,.50)
   rel=rms(((q[j]-q[l])-(p[j]-p[l]))@axis)
   x['valid']=x.corrections
   assert len(idx)==(52 if short else 676)
  else:
   ts=x.stamp.values;assert np.array_equal(ts,stamp[:len(ts)])
   idx=np.arange(len(ts));p=xyz[idx];q=x[['x','y','z']].values
   b=nearest(ts,ts+10**9);l=np.flatnonzero((b>idx)&(abs(ts[b]-ts-10**9)<=60000000));j=b[l]
   est=Rotation.from_quat(x[['qx','qy','qz','qw']].values)
   rel=rms(np.linalg.norm(est[l].inv().apply(q[j]-q[l])-Rotation.from_matrix(rot[l]).inv().apply(p[j]-p[l]),axis=1))
   x['core_ms']=x.total_ms-x.load_ms
  err=q-p;ax=err@axis;e=np.linalg.norm(err,axis=1)
  runs=sh.loss_runs(abs(ax)>2,ts[idx]) if shield else losses(ts,e)
  events.extend([dict(scene=k,arm=arm,start=(i-ts[0])*1e-9,end=(j-ts[0])*1e-9) for i,j in runs])
  x['time']=(ts-ts[0])*1e-9;x['axis_error']=np.nan;x['position_error']=np.nan
  x.loc[idx,'axis_error']=ax;x.loc[idx,'position_error']=e
  if arm=='S':
   x=x.join(a,rsuffix='_wp')
   if not shield:x=x.join(pd.read_csv(folder/'detail.csv'),rsuffix='_detail')
   x.to_csv(dst/(k+'.csv.gz'),index=False)
  x[['time','axis_error','position_error']].to_csv(dst/(k+'_'+arm+'_errors.csv'),index=False)
  for name in ['core_ms','total_ms','callback_wall_ms','analysis_ms','match_ms','select_ms','lm_ms']:
   if name not in x:continue
   v=x[name]
   times.append(dict(scene=k,arm=arm,metric=name,mean=v.mean(),median=v.median(),p95=v.quantile(.95),maximum=v.max()))
  row=dict(scene=k,arm=arm,n=len(x),pairs=len(idx),ate=rms(e),along=rms(ax),relative=rel,mean=e.mean(),median=np.median(e),p95=np.percentile(e,95),maximum=e.max(),events=len(runs),duration=sum((j-i)*1e-9 for i,j in runs),updates=x.valid.sum(),core=x.core_ms.median(),p95ms=x.core_ms.quantile(.95))
  rows.append(row)
  if arm==base:orig=row;oldruns=runs
 if shield:
  ok=(row['along']<=.276041 and not runs and (a.changed>0).sum()>=20) if short else (row['along']<=1.05*orig['along'] and rel<=1.05*orig['relative'] and row['duration']<=6.50 and len(runs)<=len(oldruns) and all(any(i<=y and j>=z for i,j in oldruns) for z,y in runs))
 else:
  ok=not runs and all(row[v]<=1.05*orig[v] for v in (['ate','relative'] if short else ['ate','relative','along']))
  if k=="east" and not short:ok=ok and rel<=.9*pd.read_csv("../m4_tproj/full/EXPERIMENT_RESULTS.csv").set_index(["scene","arm"]).loc[(k,"P"),"relative"]
  if k=='west' and not short:ok=ok and row['along']<=.9*pd.read_csv(t/'EXPERIMENT_RESULTS.csv').set_index(['direction','arm']).loc[(k,'H0c'),'along']
 checks[k]=dict(performance=bool(ok),cost=bool(all(row[v]<=orig[v]*1.2 for v in ['core','p95ms'])),projected=int((a.changed>0).sum()),states=a.state.value_counts().to_dict())
pd.concat(fixed).to_csv('FIXED.csv',index=False)
pd.DataFrame(events,columns=['scene','arm','start','end']).to_csv(dst/'EVENTS.csv',index=False)
d=pd.DataFrame(rows);d.to_csv(dst/'EXPERIMENT_RESULTS.csv',index=False);pd.DataFrame(times).to_csv(dst/'RUNTIME_RESULTS.csv',index=False)
data={} if short else json.load(open('results.json'))
data[mode+'_pass']=all(e['performance'] for e in checks.values())
data[mode]=checks;data[mode+'_results']=json.loads(d.to_json(orient='records'))
data['verdict']='FAIL' if not data[mode+'_pass'] else ('PENDING' if short else ('PASS' if all(e['cost'] for e in checks.values()) else 'FAIL'))
Path('results.json').write_text(json.dumps(data,indent=2)+'\n')
print(d[['scene','arm','ate','along','relative','events','duration','updates','core','p95ms']].round(6).to_string(index=False));print(checks)
