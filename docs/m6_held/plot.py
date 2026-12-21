import pandas as pd,numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
fig,axes=plt.subplots(2,2,figsize=(12,7),layout='constrained')
rows=[]
for i,k in enumerate(['east','west']):
 f=pd.read_csv('archive/'+k+'_A.csv.gz')
 p=f.proposed==1
 q=f.accepted==1
 assert (q==(f.guided==1)).all() and ((~q)|p).all()
 shift=np.c_[f.peak%23-11,f.peak//23-11,np.zeros(len(f))]*.2
 # Compare vetoed proposals at the same causal attitude and position reference.
 import json
 from pathlib import Path
 m=json.loads(Path('../../run',k,'contract.json').read_text())
 ref=pd.read_csv(Path('../../run',m['query'],'lidar_poses.csv'))
 assert np.array_equal(ref.GPSTime*1000,f.stamp)
 pos=ref[['easting','northing','altitude']].values-m['origin']
 f['proposed_error']=np.linalg.norm(f[['px','py','pz']].values+shift-pos,axis=1)
 assert np.allclose(f.proposed_error[q],f.seed_error[q],atol=.00015)
 for label,mask in [('approved',q),('vetoed',p&~q)]:
  x=f[mask]
  rows.append(dict(direction=k,status=label,n=len(x),worse=int(sum(x.proposed_error>x.prediction_error)),matched_worse=int(sum(x.match_error>x.prediction_error)),fine_both_min=x.fine_both.min(),verified_ms=x.verify_ms.median(),during_error=int(sum(x.event)),imu_gap=int(sum(x.imu_gap))))
 f[p].to_csv(k+'_proposals.csv',index=False)
 a,b=axes[i];a.plot(f.elapsed_s,f.historical_error,label='Native');a.plot(f.elapsed_s,f.error_m,label='With veto')
 a.scatter(f.elapsed_s[q],f.error_m[q],marker='x',color='red',label='Accepted',s=14)
 a.set_yscale('symlog',linthresh=.2);a.set_ylabel(k+' / error (m)');a.legend()
 for flag,name in [(q,'Accepted'),(p&~q,'Rejected')]:
  b.scatter(f.elapsed_s[flag],(f.proposed_error-f.prediction_error)[flag],s=12,label=name)
 b.axhline(0,lw=.6,color='k');b.legend();b.set_ylabel('Proposed minus predicted error (m)')
 for ax in (a,b):ax.set_xlabel('Time (s)');ax.grid(alpha=.2)
fig.savefig('events.png',dpi=115)
r=pd.DataFrame(rows);r.to_csv('TRIGGER_STATS.csv',index=False);print(r.to_string(index=False))
