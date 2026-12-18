# Descriptive only. Never feeds back into selection, matching, or grading.
import pandas as pd,numpy as np
f=pd.read_csv('TRAJECTORIES.csv.gz')
a=f[f.arm=='Peak'].groupby(['shift_m','window']).head(1).copy()
a['peak_dx']=.2*(a.peakA%23-11)
a['peak_dy']=.2*(a.peakA//23-11)
a['distance_to_undo']=np.hypot(a.peak_dx+a.shift_m*.99999986388633,a.peak_dy+a.shift_m*.0005217540816583519)
a.loc[a.peakA<0,['peak_dx','peak_dy','distance_to_undo']]=np.nan
a=a.merge(pd.read_csv('OUTCOMES.csv')[['arm','shift_m','window','success']],on=['arm','shift_m','window'])
a[['shift_m','window','frame','peakA','peakB','qualified','common','scoreA','scoreB','peak_dx','peak_dy','distance_to_undo','selected','fine','success']].to_csv('FIRST_FRAME.csv',index=False)
print(a.groupby('shift_m').agg(qualified=('qualified','sum'),close=('distance_to_undo',lambda x:(x<=.2).sum()),worst=('distance_to_undo','max'),selected=('selected','sum')))
print(a[a.success==0][['window','shift_m','qualified','peak_dx','peak_dy','fine']])
print(f.groupby(['arm',f.shift_m.abs()]).agg(q=('qualified','sum'),pairs=('pairs','sum'),wins=('wins','sum'),med=('selection_ms','median'),p95=('selection_ms',lambda x:x.quantile(.95))).to_string())
