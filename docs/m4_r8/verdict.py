import pandas as pd,json
s=pd.read_csv('FULL_LOCALIZATION_RESULTS.csv')
q=pd.read_csv('FRAMEWISE_SCALE_RESULTS.csv.gz')
summary=[]
for ds,g in s.groupby('dataset'):
 a=g.set_index('arm')
 h=a.loc['H1']
 b=dict(dataset=ds)
 for arm in ('H0','A','C'):
  r=a.loc[arm]
  rel=h[['ATE','RPE','core_ms','p95_ms']]/r[['ATE','RPE','core_ms','p95_ms']]-1
  b.update({arm+'_'+k:float(v) for k,v in rel.items()})
  noninfer=max(rel.ATE,rel.RPE)<=.05 and h.events<=r.events
  b['normal_'+arm]=bool(noninfer)
  b['benefit_'+arm]=bool(noninfer and h.duration<=r.duration and (min(rel.ATE,rel.RPE)<=-.10 or (r.duration>0 and h.duration<=.8*r.duration)))
 b['cost']=bool(b['C_core_ms']<=-.2 and b['C_p95_ms']<=.05)
 summary.append(b)
p=pd.DataFrame(summary).set_index('dataset')
p.to_csv('COMPARISONS.csv')
print(p[['H0_ATE','A_ATE','H0_RPE','A_RPE','C_core_ms','C_p95_ms','normal_H0','normal_A','benefit_H0','benefit_A','cost']].round(4).to_string())
normal=bool(p.loc[['east','west','turn','Slippage'],['normal_H0','normal_A']].values.all())
benefit=bool(p.loc[['Boreas','FusionPortable'],['benefit_H0','benefit_A']].all(axis=1).any())
runtime=bool(p.cost.all())
r=dict(task='M4-R8',design='H0/H1',runs=12,frames=len(q),normal=normal,benefit=benefit,cost=runtime,gate='eligible for further review' if normal and benefit and runtime else 'FAIL',ROS1='NOT_RUN',Orin='NOT_RUN',per_dataset=summary,results=json.loads(s[s.arm.isin(['H0','H1'])].to_json(orient='records',double_precision=12)))
open('results.json','w').write(json.dumps(r,allow_nan=False,indent=2)+'\n')
