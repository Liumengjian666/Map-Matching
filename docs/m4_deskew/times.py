from pathlib import Path
import numpy as np,hashlib,json
base=Path.home()/'m4_rt_ws/run'
out=Path('../../run').resolve()
def prepare(k):
 d=base/k;r=out/k;r.mkdir(exist_ok=True)
 meta=json.loads((d/'contract.json').read_text());src=base/meta['query']
 for name in ['anchor.tsv','imu.tsv','scans.tsv','map.pcd','contract.json']:
  link=r/name
  if not link.exists():link.symlink_to(d/name)
 tr=lambda a:np.loadtxt(src/('T_applanix_'+a+'.txt'))[:3,:3]
 rot=tr('lidar').T@tr('dmu')
 raw=src/'dmu_imu.csv'
 t=np.loadtxt(raw,delimiter=',',skiprows=1,usecols=0,dtype=np.int64)
 w=np.loadtxt(raw,delimiter=',',skiprows=1,usecols=(1,2,3))@rot.T
 times=np.loadtxt(d/'scans.tsv',usecols=0,dtype=np.int64)
 assert np.all(np.diff(t)>0)
 with open(r/'identity.csv','w') as log,open(r/'gyro','w') as gy:
  print('stamp,n,raw_n,age_ns,tmin,tmax,sha256',file=log)
  for stamp in times:
   i=t.searchsorted(stamp,side='right')-1
   assert t[i]<=stamp<t[i+1]
   print(stamp,t[i],*w[i],file=gy)
   name=str(stamp//1000);file=d/(name+'.pcd')
   if not (r/file.name).exists():(r/file.name).symlink_to(file)
   p=np.fromfile(src/(name+'.bin'),'<f4').reshape(-1,6)
   dist=np.einsum('ij,ij->i',p[:,:3],p[:,:3])
   ix=np.flatnonzero(np.isfinite(p).all(1)&(dist>=4)&(dist<=1600))
   with open(file,'rb') as f:
    while True:
     line=f.readline();assert line
     if line.startswith(b'DATA binary'):break
    assert np.array_equal(p[ix,:4],np.fromfile(f,'<f4').reshape(-1,4))
   data=np.empty(len(ix),dtype=[('id','<u4'),('dt','<f4')]);data['id']=ix;data['dt']=p[ix,5]
   assert -.1<data['dt'].min()<0<data['dt'].max()<.1
   data.tofile(r/(name+'.pcd.time'))
   print(stamp,len(ix),len(p),stamp-t[i],data['dt'].min(),data['dt'].max(),hashlib.sha256(data).hexdigest(),sep=',',file=log)
 print(k,len(times),'verified')
for k in ['east','west']:prepare(k)
