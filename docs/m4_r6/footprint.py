from pathlib import Path
import numpy as np,pandas as pd
root=Path(__file__).resolve().parent
out=[]
for label,file in [('Boreas','/media/jian/HIKVISION/M8_Boreas_Full/replay/map.pcd'),('FusionPortable','/home/jian/p64_r3_q11_r5_ws/run/corridor_complete/ndt_map_v015.pcd'),('IILABS','/home/jian/p64_r3_q11_r5_t13_ws/run/iilabs_map/map.pcd')]:
 with open(file,'rb') as f:
  for line in f:
   if line.startswith(b'FIELDS'): n=len(line.split())-1
   if line.startswith(b'POINTS'): count=int(line.split()[1])
   if line.startswith(b'DATA'):
    assert line.strip()==b'DATA binary'
    break
  x=np.fromfile(f,'<f4',count=n*count).reshape(-1,n)[:,:3]
  out.append([label,len(x),*x.min(0),*x.max(0)])
pd.DataFrame(out,columns='map points xmin ymin zmin xmax ymax zmax'.split()).to_csv(root/'bounds.csv',index=False)
