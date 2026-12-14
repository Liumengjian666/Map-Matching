from pathlib import Path
import json,pandas as pd,numpy as np
p=Path(__file__).parent
f=pd.read_csv(p/'TRAJECTORIES.csv.gz')
s=pd.read_csv(p/'EXPERIMENT_RESULTS.csv').set_index(['site','arm'])
r=pd.read_csv(p/'RUNTIME_RESULTS.csv').query("metric=='core_ms'").set_index(['site','arm'])
assert len(f)==2274 and not f.duplicated(['site','method','frame']).any()
q=f.query("site=='shield' and axis_error_m==axis_error_m").pivot(index='frame',columns='method',values='axis_error_m')
assert q.shape==(52,3) and q.notna().all().all()
blocks=q.pow(2).groupby(q.index//50).mean().pow(.5)
print(blocks)
a,b,c=[s.loc['shield',m] for m in 'ABC']
cost={i:{k:float(r.loc[(i,'C'),k]/r.loc[(i,'A'),k]-1) for k in ['median','p95']} for i in ['shield','east','west']}
g=dict(active=c.changed_frames>=20,strict_cross_arm_budget=(s.same_budget==s.frames).all(),axial=c.axial<=.2366064 and c.axial<b.axial,transverse=c.transverse<=a.transverse*1.05,position=c.ATE<=a.ATE*1.05,events=s.events.sum()==0,normal=all(s.loc[(i,'C'),k]<=s.loc[(i,'A'),k]*1.05 for i in ['east','west'] for k in ['ATE','RPE']),cost=all(v<=.05 for d in cost.values() for v in d.values()))
report=dict(phase='v2.28 §55',verdict='PASS' if all(g.values()) else 'FAIL',gates={k:bool(v) for k,v in g.items()},corrections_used=0,frames=len(f),core_fractional_change=cost,axis_rmse_50_frame_blocks_m=blocks.to_dict(),results=json.loads(s.reset_index().to_json(orient='records',double_precision=12)),ROS1='NOT_RUN',Orin='NOT_RUN')
(p/'results.json').write_text(json.dumps(report,indent=2,ensure_ascii=False)+'\n')
print(g,cost)
