from pathlib import Path
import json,pandas as pd,numpy as np
d=Path('archive')
root=Path('../../run')
table=pd.read_csv(d/'RESULTS.csv').set_index(['direction','arm'])
assert table.n.sum()==17484 and (table.n==table.updates).all()
assert table.events.sum()==0 # observed result, not a selection condition
out={};parts=[]
for k in ['east','west']:
 r=table.loc[k];g=r.loc['Geo']
 t=pd.read_csv(d/(k+'_Geo.csv.gz'));h=pd.read_csv(d/(k+'_H0c.csv.gz'))
 assert t.stamp.equals(h.stamp)
 hit=(t.fine>0)&(t.different>0)
 delta=t[['x','y','z']].values-h[['x','y','z']].values
 m=json.loads((root/k/'contract.json').read_text())
 along=delta@np.array(m['axis'])
 q=np.minimum(3,(4*t.elapsed_s/t.elapsed_s.max()).astype(int))
 for i in range(4):
  ix=q==i
  parts.append(dict(tube=k,quarter=i+1,n=int(ix.sum()),different_hits=int(hit[ix].sum()),along_delta_rms_m=np.mean(along[ix]**2)**.5,geo_minus_coarse_sse_m2=(t.error_m[ix]**2-h.error_m[ix]**2).sum()))
 x=(r.loc['Geo']/r-1)*100
 out[k]=dict(reference_pairs=len(t),different_hits=int(hit.sum()),delta_pct=x[['ate','rpe','core_median','core_p95']].to_dict('index'),map=json.loads((root/k/'map_receipt.json').read_text()))
 print(k,hit.sum(),x[['ate','rpe','core_median','core_p95']].round(3))
pd.DataFrame(parts).to_csv(d/'QUARTERS.csv',index=False)
Path('results.json').write_text(json.dumps(dict(engineering='PASS',natural_recovery='BLOCKED',selection_advantage='FAIL',ros1='NOT_RUN',orin='NOT_RUN',total=int(table.n.sum()),tunnels=out),indent=2,allow_nan=False)+'\n')
