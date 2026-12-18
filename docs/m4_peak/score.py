from pathlib import Path
old=Path('/home/jian/m4_corridor_ws/docs/m4_corridor')
body,rest=(old/'score.py').read_text().split('checks={}')
exec(body.replace("arms=['A','H0c','H1c']","arms=['Peak','Shuffle']").replace('len(a)==108','len(a)==72'))
exec('with gzip.open'+rest.split('with gzip.open')[1])
base=pd.read_csv(old/'TRAJECTORIES.csv.gz',float_precision='round_trip')
base=base[base.arm=='H0c'].reset_index(drop=True)
records=[]
for s in [0,1,-1]:
 for k in arms:
  p=run/f'{k}_{s}'
  assert np.loadtxt(p/'receipt')[-1]==0
  records.append(pd.read_csv(p/'selection.csv'))
trace=pd.concat(records,ignore_index=True)
assert len(trace)==len(f)==3642 and np.isfinite(trace.values).all()
f=pd.concat([f,trace],axis=1)
assert (f['iter']<=35).all() and ((f.hits>=250)==f.valid.astype(bool)).all()
assert not ((f.qualified==0)&(f.selected>0)).any()
assert not ((f.selected==0)&(f.fine>0)).any()
for k in arms:
 g=f[f.arm==k].reset_index(drop=True)
 for col in ['window','frame','stamp','imu','points','shift_m']:
  assert np.array_equal(g[col],base[col])
 assert np.array_equal(base.error.isna(),g.error.isna())
 cols=['px','py','pz','mx','my','mz','x','y','z','qx','qy','qz','qw','valid','hits']
 prefix=g.groupby(['window','shift_m']).selected.cumsum()==0
 print(k,'identical coarse prefix',prefix.sum())
 assert np.array_equal(g.loc[prefix,cols].values,base.loc[prefix,cols].values)
f.to_csv('TRAJECTORIES.csv.gz',index=False)
f['usable']=f.fine>0
f['joint']=f.usable & f.different.astype(bool)
assert (f.selected<=f.eligible).all()
first=f.groupby(['arm','shift_m','window']).head(1)
for col in ['px','py','pz','raw','stable','peakA','peakB','common','eligible','pairs','wins','selected','different']:
 assert first.groupby(['shift_m','window'])[col].nunique().max()==1
f.groupby(['arm','shift_m','window']).agg(frames=('frame','size'),qualified=('qualified','sum'),eligible=('eligible','mean'),paired=('pairs','sum'),wins=('wins','sum'),selected=('selected','sum'),different=('different','sum'),fine_frames=('usable','sum'),joint=('joint','sum'),fine_hits=('fine','sum'),selection_ms=('selection_ms','median'),core_ms=('core_ms','median'),core95=('core_ms',lambda x:x.quantile(.95))).to_csv('LINK.csv')
d=pd.concat([pd.read_csv('/home/jian/m4_geo_ws/docs/m4_geo/../m4_first/COMPARISON.csv',index_col=[0,1]),d])
a=pd.concat([pd.read_csv('/home/jian/m4_geo_ws/docs/m4_geo/../m4_first/PAIRED.csv'),a])
ev=a.pivot(index=['window','shift_m'],columns='arm',values='events')
q=d.loc['Peak']
checks={}
for arm in ['H1c','Shuffle']:
 b=d.loc[arm]
 checks[arm]=dict(gain=q.loc['both','fraction']>=b.loc['both','fraction']+.2,sides=all(q.loc[k,'success']>=b.loc[k,'success'] for k in ['plus','minus']))
for arm in ['A','H0c']:
 b=d.loc[arm]
 checks[arm]=dict(count=q.loc['both','success']>=b.loc['both','success'],axis=q.loc['both','axial']<=.9*b.loc['both','axial'],normal=q.loc['zero','ATE']<=1.05*b.loc['zero','ATE'],events=(ev.Peak<=ev[arm]).all())
checks['cost']={side+'_'+k:q.loc[side,k]<=1.2*d.loc[('H0c',side),k] for side in ['zero','both'] for k in ['core_ms','core_p95']}
u=f[f.shift_m!=0].groupby('arm')[['qualified','selected','usable','different','joint']].sum()
active=(u.joint>=20).all()
verdict='BLOCKED' if q.eligible.min()<8 or not active else ('PASS' if all(all(r.values()) for r in checks.values()) else 'FAIL')
d.to_csv('COMPARISON.csv')
a.to_csv('PAIRED.csv',index=False)
summary=dict(verdict=verdict,checks=checks,active=bool(active),coverage=u.to_dict(),scans=len(f),metrics=json.loads(d.loc[arms,:].reset_index().to_json(orient='records')),ROS1='NOT_RUN',Orin='NOT_RUN')
Path('results.json').write_text(json.dumps(summary,indent=2,default=bool)+'\n')
print(d.xs('both',level=1)[['success','axial','ATE','events','core_ms','core_p95']],checks,verdict)
print(u)
