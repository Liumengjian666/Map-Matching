from pathlib import Path
import numpy as np,json,hashlib,subprocess,struct,csv
from scipy.spatial.transform import Rotation,Slerp
o=Path.home()/'m4_rt_ws/run';r=Path('../../run')
for k,m,n in [('east','14-28',275),('west','14-44',163)]:
 meta=json.loads((o/k/'contract.json').read_text())
 src=o/m/'lidar_poses.csv'
 assert m==meta['map'] and hashlib.sha256(src.read_bytes()).hexdigest()==meta['hashes'][str(src.relative_to(o))]
 g=np.loadtxt(src,delimiter=',',skiprows=1)
 g[:,1:4]-=meta['origin']
 base=(g[:,0]-g[0,0])*1e-6
 rot=Slerp(base,Rotation.from_euler('XYZ',-g[:,7:10]))
 rows=[a for a in csv.reader(open(o/'objects.tsv'),delimiter='\t') if a[0]==m]
 assert len(rows)==n and np.array_equal(g[::10,0],[int(a[1]) for a in rows])
 out=r/(k+'.bin')
 assert not out.exists()
 with subprocess.Popen([r/'build/freeze',out,str(n)],stdin=subprocess.PIPE) as proc, open(k+'_map.csv','w') as log:
  print('seq,stamp,md5,raw,selected,clipped,tmin,tmax,rmin,rmax',file=log)
  for j,(_,s,name,size,tag) in enumerate(rows):
   buf=(o/m/(s+'.bin')).read_bytes()
   assert len(buf)==int(size) and hashlib.md5(buf).hexdigest()==tag
   f=np.frombuffer(buf,'<f4').reshape(-1,6)
   d=np.einsum('ij,ij->i',f[:,:3],f[:,:3])
   x=f[np.isfinite(f).all(1)&(d>=4)&(d<=1600)][::3]
   assert abs(x[:,5]).max()<.1
   raw=base[j*10]+x[:,5].astype(float)
   t=np.clip(raw,base[0],base[-1])
   y=rot(t).apply(x[:,:3])+np.column_stack([np.interp(t,base,v) for v in g[:,1:4].T])
   dist=np.linalg.norm(x[:,:3].astype(float),axis=1)
   print(m,s,tag,len(f),len(x),sum(raw!=t),x[:,5].min(),x[:,5].max(),dist.min(),dist.max(),sep=',',file=log)
   proc.stdin.write(struct.pack('<i',len(x))+np.c_[y,dist].tobytes())
 assert proc.returncode==0
 print(k,out.stat().st_size,hashlib.sha256(out.read_bytes()).hexdigest(),flush=True)
