import pandas as pd,numpy as np
records=[]
for k in ['east','west']:
 for arm in ['Full','ID','Random']:
  f=pd.read_csv(f'archive/{k}_{arm}.csv.gz')
  def first(mask):
   return int(f.frame[mask].iloc[0]) if mask.any() else None
  for mask,phase in [(f.valid==1,'updated'),(f.valid==0,'no_update'),(~f.event&(f.valid==1),'updated_outside_event'),(f.event&(f.valid==1),'updated_during_event')]:
   a=f[mask]
   if not len(a):continue
   records.append(dict(direction=k,arm=arm,phase=phase,n=len(a),first_over_half=first(f.error_m>.5),first_event=first(f.event),first_rejection=first(f.valid==0),peak=f.error_m.max(),median_core=a.core_ms.median(),p95_core=a.core_ms.quantile(.95),hits_mean=a.hits.mean(),selected_mean=a.chosen.mean(),median_front=a.front_ms.median(),median_select=a.select_ms.median(),median_solver=a.solver_ms.median(),median_residual=(a.core_ms-a.front_ms-a.select_ms-a.solver_ms).median()))
d=pd.DataFrame(records)
d.to_csv('BOUNDARY.csv',index=False)
print(d.round(2).to_string(index=False))
