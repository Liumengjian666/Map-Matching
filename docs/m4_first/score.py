from pathlib import Path
old=Path('../m4_corridor')
source=(old/'score.py').read_text()
body,rest=source.split('checks={}')
body=body.replace("arms=['A','H0c','H1c']","arms=['Lead']").replace('len(a)==108','len(a)==36')
exec(body)
exec('with gzip.open'+rest.split('with gzip.open')[1])
base=pd.read_csv(old/'TRAJECTORIES.csv.gz')
base=base[base.arm=='H1c'].reset_index(drop=True)
trace=pd.concat([pd.read_csv(run/f'Lead_{s}/step.csv') for s in [0,1,-1]],ignore_index=True)
assert len(trace)==len(f)==1821 and np.isfinite(trace.values).all()
for k in ['frame','window','stamp','imu','points','shift_m']:
 assert np.array_equal(base[k],f[k]),k
assert np.array_equal(base.error.isna(),f.error.isna())
assert (trace.ci<=1).all() and (trace.mi<=34).all() and (trace.ci+trace.mi==f['iter']).all()
assert (trace.coarse_cost<=trace.initial_cost).all() and (trace.mixed_end<=trace.mixed_start).all()
assert ((f.hits>=250)==f.valid.astype(bool)).all()
for sign in [0,1,-1]:
 assert np.loadtxt(run/f'Lead_{sign}/receipt')[-1]==0
f=pd.concat([f,trace],axis=1)
def xyz(prefix):return f[[prefix+i for i in 'xyz']].to_numpy()
f['coarse_ax_step']=(xyz('c')-xyz('p'))@axis
f['mixed_ax_step']=(xyz('m')-xyz('c'))@axis
assert abs(f.loc[f.accepted==0,'coarse_ax_step']).max()<1e-5 or f.accepted.all()
assert f.coarse_ax_step.abs().max()<.25001
f.to_csv('TRAJECTORIES.csv.gz',index=False)
d=pd.concat([pd.read_csv(old/'EXPERIMENT_RESULTS.csv',index_col=[0,1]),d])
a=pd.concat([pd.read_csv(old/'OUTCOMES.csv'),a])
events=a.pivot(index=['window','shift_m'],columns='arm',values='events')
q=d.loc['Lead']
checks=dict(repair=q.loc['both','fraction']>=d.loc[('H1c','both'),'fraction']+.2,
 sides=all(q.loc[k,'success']>=d.loc[('H1c',k),'success'] for k in ['plus','minus']))
for arm in ['A','H0c']:
 b=d.loc[arm]
 checks[arm]=dict(count=q.loc['both','success']>=b.loc['both','success'],axis=q.loc['both','axial']<=.9*b.loc['both','axial'],normal=q.loc['zero','ATE']<=1.05*b.loc['zero','ATE'],events=(events.Lead<=events[arm]).all())
ok=checks['repair'] and checks['sides'] and all(all(checks[k].values()) for k in ['A','H0c'])
verdict='BLOCKED' if q.eligible.min()<8 else ('PASS' if ok else 'FAIL')
d.to_csv('COMPARISON.csv')
a.to_csv('PAIRED.csv',index=False)
summary=dict(verdict=verdict,checks=checks,accepted=int(f.accepted.sum()),scans=len(f),metrics=json.loads(q.reset_index().to_json(orient='records')),ROS1='NOT_RUN',Orin='NOT_RUN')
Path('results.json').write_text(json.dumps(summary,indent=2,default=bool)+'\n')
print(q.round(5).T, checks,verdict)
print(f.groupby('shift_m')[['accepted','coarse_ms','mixed_ms','mi']].mean())
print('peak',pd.read_csv('RUNTIME_RESULTS.csv').RSS_KiB.max())
print(events[events.Lead>0])
print(a[a.shift_m!=0].pivot(index=['shift_m','window'],columns='arm',values='success').T)
print(f.groupby(['shift_m','window']).head(1).groupby('shift_m')[['coarse_ax_step','mixed_ax_step']].median())
