from pathlib import Path
source=Path('../m6_seed/score.py').read_text()
exec(source.split("arms=")[0])
arm='Held'
for sign in [0,.9,-.9]:
 p=run/f'held_{sign}'
 z=pd.concat([pd.read_csv(p/(q+'.csv'),float_precision='round_trip') for q in ['frames','seed','validation']],axis=1)
 assert len(z)==607 and np.isfinite(z.values).all()
 assert (z.accepted==z.guided).all() and (z.held==z.proposed*1024).all()
 assert np.allclose(z[['tx','ty','tz']],z[['px','py','pz']].values+np.c_[z.dx,z.dy,np.zeros(len(z))],atol=1e-5,rtol=0)
 assert (z.accepted==((z.mixed_pass*z.coarse_pass>0)&(z.fine_before>0)&(z.fine_after>0))).all()
 z['arm']=arm;z['shift_m']=sign;z['core_ms']=z.total_ms-z.load_ms
 for i,g in z.groupby('window'):process(g,arm,sign,i)
 exec(__import__('textwrap').dedent(source[source.index('  log='):source.index('f=pd.concat')]).replace("'probe_ms'","'probe_ms','verify_ms'"))
exec(source[source.index('f=pd.concat'):source.index('assert len(a)==')])
assert len(a)==36 and a.eligible.all() and (a.groupby('shift_m').pairs.sum()==445).all()
a.to_csv('OUTCOMES.csv',index=False)
pd.DataFrame(eventlog,columns='arm shift_m window start_ns end_ns'.split()).to_csv('EVENTS.csv',index=False)
pd.DataFrame(times,columns='arm shift_m metric mean median p95 maximum RSS_KiB wall_s active_hz process_hz'.split()).to_csv('RUNTIME_RESULTS.csv',index=False)
f.to_csv('TRAJECTORIES.csv.gz',index=False)
def read(d):return pd.read_csv(d/'TRAJECTORIES.csv.gz',float_precision='round_trip')
h=read(old);h=h[(h.arm=='A')&(h.shift_m==0)]
b=read(Path('../m6_seed'));b=b[b.arm.isin(['H0c','G0']) & b.shift_m.isin([0,.9,-.9])]
new=f.copy()
f=pd.concat([new,h,b],ignore_index=True)
assert f.groupby(['window','frame'])[['stamp','imu','points','ref_dt_ms']].nunique().max().max()==1
first=f.groupby(['arm','shift_m','window']).head(1)
g=first[first.arm.isin(['Held','G0'])].copy()
g.loc[g.arm=='G0','proposed']=g.guided
assert g.groupby(['window','shift_m'])['px py pz peak even odd common proposed'.split()].nunique().max().max()==1
initial=g[(g.arm=='Held')&(g.shift_m!=0)]
initial.merge(a,on=['window','shift_m','arm']).to_csv('FIRST_FRAME.csv',index=False)
cols='stamp valid hits iter px py pz mx my mz x y z qx qy qz qw'.split()
zero=new[new.shift_m==0]
eq=not zero.guided.any() and np.array_equal(zero[cols],h[cols])
a=pd.concat([a,pd.read_csv('../m6_seed/OUTCOMES.csv')],ignore_index=True)
exec(source[source.index('rows=[]'):source.index('ev=a.pivot')].replace("['A']+arms","['Held','H0c','G0']").replace("if arm=='A' and key.endswith('09'):continue","if key not in ['both09','p09','m09'] and (key!='zero' or arm=='H0c'):continue"))
ev=a[a.shift_m.abs()==.9].pivot(index=['window','shift_m'],columns='arm',values='events')
q=d.loc['Held','both09'];base=d.loc['H0c','both09']
checks=dict(zero=eq,accepted=initial.accepted.sum()>=20,success=q.success>=22,axis=q.axial<=.90*base.axial,events=(ev.Held<=ev.H0c).all())
report=dict(verdict='PASS' if all(checks.values()) else 'FAIL',checks=checks,first=int(initial.accepted.sum()),results=json.loads(d.reset_index().to_json(orient='records')))
Path('corridor.json').write_text(json.dumps(report,indent=2,default=bool)+'\n')
print(checks,initial.accepted.sum(),new.groupby('shift_m')[['proposed','guided']].sum(),d[['success','axial','ATE','events','duration','core_ms']])
exec(source[source.index('with gzip.open'):].replace("glob('*_*')","glob('held_*')"))
