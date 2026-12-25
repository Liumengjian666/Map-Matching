import numpy as np,pandas as pd
mask=pd.read_csv('../m4_deskew/archive/west_A.csv.gz').event
out=[]
for k in ['east','west']:
 for s in [7,19,31]:
  u=pd.read_csv(f'archive/{k}_U{s}.csv.gz')
  for label,path in [('old_uniform','m4_budget'),('stratified','m7_radix')]:
   h=pd.read_csv(f'../{path}/archive/{k}_H{s}.csv.gz')
   assert np.array_equal(u.stamp,h.stamp)
   diff=np.linalg.norm((u[['x','y','z']]-h[['x','y','z']]).values,axis=1)
   i=diff.argmax()
   out.append(dict(k=k,seed=s,compare=label,historical_along=np.mean(h.along_m**2)**.5,west209=np.mean(h.along_m[mask]**2)**.5 if k=='west' else None,peak_frame=i,peak_s=u.elapsed_s[i],post_gap=diff[i],pred_gap=np.linalg.norm((u[['px','py','pz']]-h[['px','py','pz']]).values[i]),iterations_old=h['iter'][i],iterations_new=u['iter'][i],gap_frames_over_5cm=(diff>.05).sum()))
d=pd.DataFrame(out);d.to_csv('ATTRIBUTION.csv',index=False);print(d.round(5).to_string(index=False))
