import numpy as np,ctypes as ct,sys,time,json,hashlib,csv,os
from pathlib import Path
from scipy.spatial.transform import Rotation
import open3d as o3d
from concurrent.futures import ThreadPoolExecutor
now=time.perf_counter
r=Path('../../run').resolve()
k,mode=sys.argv[1:]
out=r/mode/k;out.mkdir(parents=True,exist_ok=False)
d=Path.home()/'m4_deskew_ws/run'/k
meta=json.loads((d/'contract.json').read_text())
src=Path.home()/'m4_rt_ws/run'/meta['query']
# Reuse real raw DMU samples, not the zero-order-held propagation grid.
tr=lambda s:np.loadtxt(src/('T_applanix_'+s+'.txt'))
l=tr('lidar');u=tr('dmu')
rot=l[:3,:3].T@u[:3,:3]
lever=l[:3,:3].T@(l[:3,3]-u[:3,3])
imu=src/'dmu_imu.csv'
ts=np.loadtxt(imu,delimiter=',',skiprows=1,usecols=0,dtype=np.int64)
v=np.loadtxt(imu,delimiter=',',skiprows=1)
w=v[:,1:4]@rot.T
a=v[:,4:7]@rot.T
alpha=np.vstack([np.zeros(3),np.diff(w,axis=0)/(np.diff(ts)*1e-9)[:,None]])
a+=np.cross(alpha,lever)+np.cross(w,np.cross(w,lever))
imu=np.ascontiguousarray(np.column_stack([ts*1e-9,w,a]))
anchor=np.loadtxt(d/'anchor.tsv')
T=np.eye(4);T[:3,3]=anchor[:3];T[:3,:3]=Rotation.from_quat(anchor[4:]).as_matrix()
def pcd(f):
 with f.open('rb') as stream:
  for _ in range(20):
   if stream.readline().startswith(b'DATA binary'):break
  else:raise ValueError(f)
  return np.fromfile(stream,'<f4').reshape(-1,4)
def cloud(x):
 c=o3d.geometry.PointCloud();c.points=o3d.utility.Vector3dVector(x.astype(float));return c
source=(r/'author/scripts/global_localization.py').read_text().splitlines(True)
def lines(a,b):return ''.join(source[a-1:b])
MAP_VOXEL_SIZE=.4;SCAN_VOXEL_SIZE=.1;FOV=2*np.pi;FOV_FAR=150
exec((lines(42,61)+lines(79,107)+lines(113,113)+lines(160,166)).replace('o3d.registration','o3d.pipelines.registration').replace('pose_to_mat(cur_odom)','cur_odom'))
t0=now()
mp=voxel_down_sample(cloud(pcd(d/'map.pcd')[:,:3]),MAP_VOXEL_SIZE)
print('map',len(mp.points),now()-t0,flush=True)
def correct(i,pts,od,seed):
 start=now()
 local=crop_global_map_in_FOV(mp,seed,od)
 scan=cloud(pts)
 c,f=registration_at_scale(scan,local,seed,5)
 result,fit=registration_at_scale(scan,local,c,1)
 assert np.isfinite(result).all() and abs(np.linalg.det(result[:3,:3])-1)<1e-5
 return i,start,now(),len(local.points),f,fit,result
lib=ct.CDLL(str(r/'build/core.so'))
lib.start_rt();step=lib.step_rt
step.argtypes=[ct.c_double,ct.c_int,ct.c_void_p,ct.c_int,ct.c_void_p,ct.c_void_p,ct.c_void_p]
pool=ThreadPoolExecutor(max_workers=1)
scans=[x.split() for x in (d/'scans.tsv').read_text().splitlines()]
ids=list(csv.DictReader(open(d/'identity.csv')))
assert len(scans)==len(ids)==meta['n']
if mode=='smoke':scans=scans[:20]
log=open(out/'frames.csv','x',buffering=1);fix=open(out/'fixes.csv','x',buffering=1)
cols=lambda s:','.join(s+str(j) for j in range(16))
print('i,mid,end,raw,kept,imu,imu_age_ms,n,down,used,tree,localized,fix_i,io_ms,local_ms,active_ms,delay_ms,queue_ms,elapsed,'+cols('o')+','+cols('m'),file=log)
print('i,start,finish,ms,map_points,coarse_fitness,fitness,accepted,'+cols('m'),file=fix)
future=None;ready=-1;last=-1;nf=0
def apply():
 global future,T,ready,last,nf
 idx,begin,finish,n,c,f,res=future.result();future=None
 print(idx,begin-origin,finish-origin,1000*(finish-begin),n,c,f,int(f>.95),*res.ravel(),file=fix,sep=',')
 if f>.95:T=res;last=idx;nf+=1
 ready=finish+2.
for i,(mid,name) in enumerate(scans):
 mid=int(mid);row=ids[i];assert int(row['stamp'])==mid
 edge=mid+int(round(float(row['tmax'])*1e9))
 if not i:origin=now();epoch=edge;offset=ts.searchsorted(mid+round(float(row['tmin'])*1e9))
 due=origin+(edge-epoch)*1e-9
 time.sleep(max(0,due-now()))
 start=now()
 raw=pcd(d/name);side=np.fromfile(d/(name+'.time'),dtype=[('id','<u4'),('dt','<f4')])
 io=now()
 assert len(raw)==int(row['n'])==len(side) and hashlib.sha256(side).hexdigest()==row['sha256']
 xyz=raw[::4];dt=side['dt'][::4].astype(float);mask=(xyz[:,:3]**2).sum(1)>4
 pts=np.ascontiguousarray(np.column_stack([xyz[mask],(dt[mask]-float(side['dt'].min()))*1000]),dtype='f4')
 assert np.all(np.diff(pts[:,4])>=0)
 beg=mid/1e9+float(side['dt'].min())
 end=round((beg+float(pts[-1,4])*.001)*1e9)
 stop=ts.searchsorted(end,side='right')
 meas=imu[offset:stop];offset=stop;real_count=len(meas)
 if not real_count:
  assert stop>0
  meas=imu[stop-1:stop].copy();meas[0,0]=end*1e-9
 report=np.zeros(19);world=np.empty((len(pts),3),'f4')
 t0=now();n=step(beg,len(pts),pts.ctypes.data,len(meas),meas.ctypes.data,report.ctypes.data,world.ctypes.data)
 local=now()-t0
 assert n>=0 and (not n or n==len(pts)) and np.isfinite(report).all()
 od=report[:16].reshape(4,4)
 if n:
  assert abs(np.linalg.det(od[:3,:3])-1)<1e-5 and np.isfinite(world).all()
  if future and future.done():apply()
  if future is None and now()>=ready and (last>=0 or ready<0):future=pool.submit(correct,i,world,od.copy(),T.copy())
 finish=now()
 print(i,mid,end,len(raw),len(pts),real_count,(end-ts[stop-1])/1e6,n,*report[16:],int(last>=0 and n>0),last,1000*(io-start),1000*local,1000*(finish-start),1000*(finish-due),1000*(start-due),finish-origin,*od.ravel(),*T.ravel(),file=log,sep=',')
 if not i%200:print(i,n,nf,finish-origin,flush=True)
 if ready>=0 and last<0:break
if future:apply()
pool.shutdown()
print('done',i+1,nf,now()-origin,flush=True)
assert nf and i+1==len(scans)
