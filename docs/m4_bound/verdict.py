from pathlib import Path
import json
import pandas as pd
import numpy as np
g=pd.read_csv('TRAJECTORIES.csv.gz')
s=pd.read_csv('EXPERIMENT_RESULTS.csv').set_index(['site','arm'])
cost=pd.read_csv('RUNTIME_RESULTS.csv').query('metric=="core_ms"').drop(columns="metric").set_index(['site','arm'])
q=json.load(open('gate.json'))
out={'fixed_gate':q,'windows':{},'formal_frames':len(g),'engineering':'PASS','full':'NOT_RUN','ros1':'NOT_RUN','orin':'NOT_RUN'}
assert q['passed'] and len(g)==2631
for site in ['shield','east','west','turn']:
 a,b,c=[s.loc[site,arm] for arm in 'ABC']
 u=cost.loc[site,'C']/cost.loc[site,'A']
 sh=site=='shield'
 timing=bool(max(u['median'],u.p95)<=(1.2 if sh else 1.05) and (not sh or cost.loc[site,'C'].p95<100))
 accuracy=bool(c.events==0 and c.ATE<=1.05*a.ATE and (c.RPE<=1.05*a.RPE if not sh else
   c.distinct_assignments>=20 and c.axial<=.9*min(a.axial,b.axial) and c.ATE<=1.05*b.ATE and c.transverse<=1.05*min(a.transverse,b.transverse)))
 out['windows'][site]=dict(accuracy=accuracy,cost=timing,median_pct=100*(u['median']-1),p95_pct=100*(u.p95-1))
for arm in 'BC':
 for ds in ('shield','iilabs'):
  d=pd.read_csv('../../run/main/'+ds+'/'+arm+'/end.csv',names='stamp frame arm n terminal accepted start end shift'.split())
  assert len(d)==(200 if ds=='shield' else 677) and (20*d.terminal>=19*d.n).all()
  assert (d.end[d.accepted>0]<d.start[d.accepted>0]).all()
  if ds=='iilabs':
   assert d.n.sum()==0
   continue
  a=g[(g.site=='shield')&(g.method==arm)].reset_index(drop=True)
  assert np.array_equal(a.stamp_ns,d.stamp) and np.array_equal(a.coarse,d.n)
  active=d.n>0
  late=a.loc[a.axis_error_m.abs()>2,'time_s']
  no=a.loc[a.corrections==0,'frame']
  out[arm]=dict(active=int(active.sum()),active_no_accept=int((active&(d.accepted==0)).sum()),tiny_under_mm=int((active&(d['shift']<.001)).sum()),active_updates=int(a.corrections[active].sum()),min_support=float((d.terminal[active]/d.n[active]).min()),first_no_update_frame=int(no.iloc[0]) if len(no) else None,first_over_2m=float(late.iloc[0]) if len(late) else None)
  print(arm,d[active].accepted.value_counts().to_dict(),a.iloc[:20].core_ms.median(),a.iloc[:20].effective.mean())
out['status']='PASS' if all(x['cost'] and x['accuracy'] for x in out['windows'].values()) else 'FAIL'
Path('results.json').write_text(json.dumps(out,indent=2)+'\n')
print(json.dumps(out,indent=1))
t=pd.read_csv('TRIALS.csv')
print(pd.crosstab([t['mode'],t.decision],t.new<t.old))
print(t[(t.frame==159)&(t['mode']=='C')][['support','shared','penalty','fine','decision']].round(4).to_string(index=False))
