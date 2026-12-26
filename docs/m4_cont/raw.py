import numpy as np, json, csv, hashlib, sys
from pathlib import Path
from scipy.spatial.transform import Rotation,Slerp
k=sys.argv[1]
o=Path.home()/'m4_rt_ws/run'
meta=json.loads((o/k/'contract.json').read_text())
m=meta['map'];src=o/m/'lidar_poses.csv'
assert m==dict(east='14-28',west='14-44')[k] and hashlib.sha256(src.read_bytes()).hexdigest()==meta['hashes'][m+'/lidar_poses.csv']
g=np.loadtxt(src,delimiter=',',skiprows=1);g[:,1:4]-=meta['origin']
base=(g[:,0]-g[0,0])*1e-6
rot=Slerp(base,Rotation.from_euler('XYZ',-g[:,7:10]))
rows=[a for a in csv.reader(open(o/'objects.tsv'),delimiter='\t') if a[0]==m]
assert np.array_equal(g[::10,0],[int(a[1]) for a in rows])
def world(t):
 t=np.clip(t,base[0],base[-1])
 return rot(t).apply(x[:,:3])+np.column_stack([np.interp(t,base,v) for v in g[:,1:4].T])
for j,(_,s,name,size,tag) in enumerate(rows):
 buf=(o/m/(s+'.bin')).read_bytes()
 assert len(buf)==int(size) and hashlib.md5(buf).hexdigest()==tag
 f=np.frombuffer(buf,'<f4').reshape(-1,6)
 d=np.einsum('ij,ij->i',f[:,:3],f[:,:3])
 x=f[np.isfinite(f).all(1)&(d>=4)&(d<=1600)][::3]
 a=world(base[j*10]+x[:,5].astype(float));b=world(base[j*10]+x[:,5])
 sys.stdout.buffer.write(np.ascontiguousarray(np.c_[a,b.astype('f4').astype(float),np.full(len(a),j)]).tobytes())
