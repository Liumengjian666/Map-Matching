"""Read-only collation of closed stages. No trajectory filtering or reruns."""
from pathlib import Path
import pandas as pd
import matplotlib.pyplot as plt
tables=[]
for path,arms in [('EXPERIMENT_RESULTS.csv',['Fast']),('../hdl_deskew/EXPERIMENT_RESULTS.csv',['HDLc']),('../m4_cond/EXPERIMENT_RESULTS.csv',['A','H0c','H1c','Gate','Cond']),('../m3_hv/EXPERIMENT_RESULTS.csv',['Plane','Off'])]:
 x=pd.read_csv(path)
 x=x[x.arm.isin(arms)].copy()
 assert len(x)==2*len(arms) and not x.duplicated(['direction','arm']).any()
 x['source']=path
 tables.append(x)
d=pd.concat(tables)
assert (d.n==d.direction.map(dict(east=2390,west=1770))).all()
cols='direction arm n ate along rpe events duration core_median core_p95 rss_mib source'.split()
d[cols].to_csv('PAPER_EVIDENCE.csv',index=False)
fig,axes=plt.subplots(1,2,figsize=(12,5),layout='constrained')
for ax,k in zip(axes,['east','west']):
 x=d[d.direction==k].set_index('arm').loc[['HDLc','A','H0c','Fast','H1c','Gate','Cond','Plane','Off']]
 print(x[['ate','along','rpe','core_median']].round(5))
 for i,(name,row) in enumerate(x.iterrows()):
  ax.barh(name,row.ate*100,color=['gray','gray','teal','teal','darkorange','darkorange','darkorange','slateblue','slateblue'][i])
  ax.text(row.ate*100+.1,i,f'{row.ate*100:.2f}',va='center')
 ax.set_xlim(0,x.ate.max()*120);ax.set_title(k+' / Boreas Road Trip');ax.set_xlabel('3D position RMSE (cm)');ax.invert_yaxis()
fig.savefig('paper_evidence.png',dpi=135)
