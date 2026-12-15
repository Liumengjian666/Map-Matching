import csv,json,sys,hashlib
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.spatial import cKDTree
sys.path.insert(0,'/home/jian/m8_full_ws/docs/m8_full')
import prepare as m8
root=Path('../../run').resolve()
pairs={'east':('14-28','14-38',2390),'west':('14-44','14-34',1770)}
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def inputs(key):
 m,t,n=pairs[key];r=root/key;r.mkdir(exist_ok=True)
 ref=np.loadtxt(root/t/'lidar_poses.csv',delimiter=',',skiprows=1)
 g=np.loadtxt(root/m/'lidar_poses.csv',delimiter=',',skiprows=1)
 origin=np.floor(g[0,1:4])
 axis=g[-1,1:4]-g[0,1:4];axis[2]=0;axis/=np.linalg.norm(axis)
 offsets=cKDTree(g[:,1:4]).query(ref[:,1:4])[0]
 assert len(ref)==n and np.linalg.norm(ref[0,4:7])<.01
 times=ref[:,0].astype('int64')*1000
 assert (np.diff(times)>0).all()
 q=Rotation.from_euler('XYZ',-ref[0,7:10])
 np.savetxt(r/'anchor.tsv',[np.r_[ref[0,1:4]-origin,0.,q.as_quat()]],fmt='%.17g')
 tr=lambda s:np.loadtxt(root/t/('T_applanix_'+s+'.txt'))
 l=tr('lidar');u=tr('dmu')
 rot=l[:3,:3].T@u[:3,:3]
 assert np.linalg.norm(rot.T@rot-np.eye(3))<1e-5 and abs(np.linalg.det(rot)-1)<1e-5
 lever=l[:3,:3].T@(l[:3,3]-u[:3,3])
 data=root/t/'dmu_imu.csv'
 raw=np.loadtxt(data,delimiter=',',skiprows=1)
 stamp=np.loadtxt(data,dtype=np.int64,usecols=0,delimiter=',',skiprows=1)
 dt=np.diff(stamp)*1e-9
 assert np.all(dt>0) and stamp[0]<=times[0] and stamp[-1]>=times[-1]
 w=raw[:,1:4]@rot.T
 a=raw[:,4:7]@rot.T
 alpha=np.vstack([np.zeros(3),np.diff(w,axis=0)/dt[:,None]])
 a+=np.cross(alpha,lever)+np.cross(w,np.cross(w,lever))
 first=np.searchsorted(stamp,times[0],side='right')-1
 force=q.apply(a[:first+1].mean(0))
 assert np.linalg.norm(force-[0,0,9.80665])<.6 and times[0]-stamp[first]<10000000
 gaps=np.flatnonzero(dt>.020)
 events=[[int(stamp[i]),int(stamp[i+1])] for i in gaps]
 # The sample at index i propagates the following interval, never earlier time.
 grid=np.union1d(times,stamp[(stamp>times[0])&(stamp<times[-1])])
 with open(r/'imu.tsv','w') as out:
  def emit(ts,i):print(ts,*a[i],*w[i],file=out)
  emit(times[0],first)
  for x,y in zip(grid,grid[1:]):
   i=np.searchsorted(stamp,x,side='right')-1
   for k in range(x+5000000,y,5000000):emit(k,i)
   emit(y,i)
 with open(r/'scans.tsv','w') as out:
  for ts in times:print(ts,str(ts//1000)+'.pcd',file=out)
 meta=dict(map=m,query=t,n=n,origin=origin.tolist(),axis=axis.tolist(),max_track_distance=float(offsets.max()),median_track_distance=float(np.median(offsets)),gaps=events,raw_imu=len(raw),seed_velocity=ref[0,4:7].tolist(),force=force.tolist(),lever=lever.tolist(),initial_imu_age_ns=int(times[0]-stamp[first]),hashes={str(p.relative_to(root)):sha(p) for d in [root/m,root/t,r] for p in d.iterdir() if p.suffix in ['.tsv','.txt','.csv','.pdf']})
 (r/'contract.json').write_text(json.dumps(meta,indent=2))
 print(key,n,force,lever,len(events),offsets.max())
 return r,meta
def decode(key):
 r=root/key
 meta=json.loads((r/'contract.json').read_text())
 m,t=meta['map'],meta['query']
 rows=list(csv.reader(open(root/'objects.tsv'),delimiter='\t'))
 mapping=[row for row in rows if row[0]==m];testing=[row for row in rows if row[0]==t]
 assert len(testing)==meta['n']
 with open(r/'integrity.csv','w') as log:
  print('seq,stamp,size,md5,points,tmin,tmax',file=log)
  for seq,s,name,size,tag in mapping+testing:
   path=root/seq/(s+'.bin');buf=path.read_bytes()
   assert len(buf)==int(size) and hashlib.md5(buf).hexdigest()==tag
   p=np.frombuffer(buf,'<f4').reshape(-1,6)
   assert np.isfinite(p[:,5]).all() and np.max(abs(p[:,5]))<.10
   print(seq,s,size,tag,len(p),p[:,5].min(),p[:,5].max(),sep=',',file=log)
   if seq==t and not (r/(s+'.pcd')).exists():
    m8.save_pcd(r/(s+'.pcd'),m8.input_cloud(root,(seq,s,name,size,tag))[:,:4])
 if not (r/'map.pcd').exists():
  g=np.loadtxt(root/m/'lidar_poses.csv',delimiter=',',skiprows=1)
  g[:,1:4]-=meta['origin']
  m8.read_poses=lambda *_:(g,Rotation.from_euler('XYZ',-g[:,7:10]))
  m8.map_full(root,root,r,mapping)
 assert sha(r/'map.pcd')==json.loads((r/'map_receipt.json').read_text())['sha256']
 print(key,'verified',len(mapping),len(testing))
if __name__=='__main__':
 for key in pairs:(inputs if sys.argv[1]=='inputs' else decode)(key)
