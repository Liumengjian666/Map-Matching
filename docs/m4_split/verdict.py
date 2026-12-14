from pathlib import Path
import pandas as pd,json
p=Path(__file__).parent
g=pd.read_csv(p/'TRAJECTORIES.csv.gz')
s=pd.read_csv(p/'EXPERIMENT_RESULTS.csv').set_index(['site','arm'])
r=pd.read_csv(p/'RUNTIME_RESULTS.csv').query("metric=='core_ms'").set_index(['site','arm'])
assert len(g)==2274 and not g.duplicated(['site','method','frame']).any()
a,b,c=[s.loc['shield',m] for m in 'ABC']
cost={i:{k:float(r.loc[(i,'C'),k]/r.loc[(i,'A'),k]-1) for k in ['median','p95']} for i in ['shield','east','west']}
x=g[g.site=='shield']
q=x.pivot(index='frame',columns='method',values='axis_error_m')
assert len(q.dropna())==52
blocks=q.groupby(q.index//50).apply(lambda f:(f**2).mean()**.5)
gates=dict(direction=json.loads((p/'gate.json').read_text())['direction_pass'],active=x.query("method=='C'").submit.sum()>=20,axial=c.axial<=.2366064 and c.axial<b.axial,transverse=c.transverse<=a.transverse*1.05,position=c.ATE<=a.ATE*1.05,events=s.events.sum()==0,normal=all(s.loc[(i,'C'),k]<=s.loc[(i,'A'),k]*1.05 for i in ['east','west'] for k in ['ATE','RPE']),cost=all(v<=.05 for d in cost.values() for v in d.values()))
report=dict(phase='v2.29 §56',verdict='PASS' if all(gates.values()) else 'FAIL',gates={k:bool(v) for k,v in gates.items()},compile_fixes=1,algorithm_changes_after_evaluation=0,frames=len(g),core_fractional_change=cost,axis_rmse_50_frame_blocks_m=blocks.to_dict(),signed_axis_mean_m=q.mean().to_dict(),results=json.loads(s.reset_index().to_json(orient='records',double_precision=12)),ROS1='NOT_RUN',Orin='NOT_RUN')
(p/'results.json').write_text(json.dumps(report,indent=2,ensure_ascii=False)+'\n')
print(report['gates'],cost,c.axial/b.axial-1,c.axial/a.axial-1)
