#!/usr/bin/env python3
import sys
from pathlib import Path
import numpy as np
import pandas as pd

root=Path(sys.argv[1])
fixture=Path('/home/jian/p64_r3_q11_r5_t11_ws/run/assets')
rows=[]
aggregate=[]
for area in ('east','west','turn'):
    columns=['stamp_ns','offset_ns']+[f'p{k}' for k in range(16)]
    ref=pd.read_csv(fixture/area/'reference.tsv',sep=r'\s+',header=None,names=columns)
    f=pd.read_csv(root/'run/normal'/f'{area}.csv')
    f=f.merge(ref[['stamp_ns','p3','p7','p11']],on='stamp_ns',how='left',validate='many_to_one')
    data=f[['x','y','z']].to_numpy()-f[['p3','p7','p11']].to_numpy()
    f['error']=np.linalg.norm(data,axis=1)
    f['area']=area
    aggregate.append(f)
tracks=pd.concat(aggregate)
for name,data in [*tracks.groupby('area'),('combined',tracks)]:
    baseline=np.sqrt(np.mean(data[data.arm=='A'].error.dropna()**2))
    expected=len(data[data.arm=='A'])
    for arm,f in data.groupby('arm'):
        e=f.error.dropna()
        rms=np.sqrt(np.mean(e**2))
        rows.append(dict(area=name,arm=arm,outputs=len(f),pairs=len(e),ate_rmse_m=rms,p95_m=e.quantile(.95),
            max_m=e.max(),increment_pct=100*(rms/baseline-1),median_points=f.selected.median(),
            median_replacements=f.replaced.median(),core_median_ms=f.core_ms.median(),
            core_p95_ms=f.core_ms.quantile(.95),native_observations=int(f.corrections.sum()),
            status='PASS' if rms<=1.05*baseline and len(f)==expected else 'FAIL'))
out=root/'docs/m4_surface_ndt'
pd.DataFrame(rows).to_csv(out/'NORMAL_SCENE_REGRESSION.csv',index=False,float_format='%.10g')
tracks.drop(columns=['p3','p7','p11']).to_csv(out/'IILABS_NORMAL_TRAJECTORIES.csv.gz',index=False,
    compression={'method':'gzip','mtime':0},float_format='%.12g')
print(pd.DataFrame(rows).to_string(index=False))
