import pandas as pd,json
s=pd.read_csv('FULL_LOCALIZATION_RESULTS.csv')
q=pd.read_csv('FRAMEWISE_SCALE_RESULTS.csv.gz')
summary=[]
for ds,g in s.groupby('dataset'):
 a=g.set_index('arm')
 h=a.loc['H1c']
 b=dict(dataset=ds)
 for arm in ('H0c','A','C'):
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
print(p[['H0c_ATE','A_ATE','H0c_RPE','A_RPE','C_core_ms','C_p95_ms','normal_H0c','normal_A','benefit_H0c','benefit_A','cost']].round(4).to_string())
normal=bool(p.loc[['east','west','turn','Slippage'],['normal_H0c','normal_A']].values.all())
benefit=bool(p.loc[['Boreas','FusionPortable'],['benefit_H0c','benefit_A']].all(axis=1).any())
runtime=bool(p.cost.all())
r=dict(task='M4-R9',design='H0c/H1c',runs=12,frames=len(q),normal=normal,benefit=benefit,cost=runtime,gate='eligible for further review' if normal and benefit and runtime else 'FAIL',ROS1='NOT_RUN',Orin='NOT_RUN',per_dataset=summary,results=json.loads(s[s.arm.isin(['H0c','H1c'])].to_json(orient='records',double_precision=12)))
open('results.json','w').write(json.dumps(r,allow_nan=False,indent=2)+'\n')
rows=[]
for ds,g in s.groupby('dataset'):
 a=g.set_index('arm')
 for x,y in [('H0c','H0'),('H1c','H1'),('H1','H0'),('H1c','H0c'),('H1c','A'),('H1c','C')]:
  row=dict(dataset=ds,test=x,base=y)
  for k in ['ATE','RPE','core_ms','p95_ms','events','duration','effective','iterations','fine_mass']:
   row[k+'_delta']=a.loc[x,k]-a.loc[y,k]
   if a.loc[y,k]!=0:row[k+'_pct']=100*row[k+'_delta']/a.loc[y,k]
  rows.append(row)
pd.DataFrame(rows).to_csv('FACTORIAL_COMPARISON.csv',index=False)
m=pd.DataFrame(rows)
keys=[k for k in m if k.endswith('_delta')]
d=m[m.test.eq('H1c') & m.base.eq('H0c')].set_index('dataset')[keys]-m[m.test.eq('H1') & m.base.eq('H0')].set_index('dataset')[keys]
d['test']='H1c-H0c';d['base']='H1-H0'
pd.concat([m,d.reset_index()]).to_csv('FACTORIAL_COMPARISON.csv',index=False)
