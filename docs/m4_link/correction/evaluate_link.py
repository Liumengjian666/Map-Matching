import pandas as pd,numpy as np,json,re,sys,gzip
from pathlib import Path
from scipy.spatial.transform import Rotation
out=Path(__file__).resolve().parent.parent
run=out.parents[1]/'run2'
exec(Path('../m4_r6/eval.py').read_text().split('def rms')[0])
run=Path(__file__).resolve().parents[3]/'run2'
rows=[];cost=[];scans=[];fix=[];logs=[]
def rms(x):return np.sqrt(np.nanmean(x*x))
for ds,src in data.items():
 d=run/'short'/ds/'H1'
 for phase in ['fixed','short']:
  path=run/phase/ds/'H1'
  if not path.exists():continue
  for suff in ['.log','.time']:
   txt=path.with_suffix(suff).read_text()
   logs.append(str(path.relative_to(run))+suff+'\n'+txt)
   if suff=='.time':assert 'Exit status: 0' in txt
 if ds!='Slippage':
  u=run/'fixed'/ds/'H1'
  a=pd.concat([pd.read_csv(u/'layers.csv'),pd.read_csv(u/'link.csv')],axis=1)
  a['dataset']=ds
  a['fd']=float(re.search('finite_diff (\\S+)',u.with_suffix('.log').read_text())[1])
  raw=np.loadtxt(u/'fixed',delimiter=',',skiprows=1)
  hist=np.loadtxt(Path('/home/jian/m4_r8_ws/run/fixed')/ds/'H0/fixed',delimiter=',',skiprows=1)
  assert np.array_equal(raw[:,:17],hist[:,:17])
  a['delta_m']=np.linalg.norm(raw[:,[20,24,28]]-hist[:,[20,24,28]],axis=1)
  fix.append(pd.concat([a,pd.DataFrame(raw[:,17:],columns=['T'+str(k) for k in range(16)])],axis=1))
 t=pd.read_csv(d/'trajectory.csv',float_precision='round_trip')
 h=pd.read_csv(Path('/home/jian/m4_r8_ws/run/full')/ds/'H0/trajectory.csv',nrows=len(t),float_precision='round_trip')
 b=pd.concat([pd.read_csv(d/'layers.csv'),pd.read_csv(d/'link.csv')],axis=1)
 assert len(t)==len(b)==100 and np.array_equal(t.stamp_ns,h.stamp_ns) and np.array_equal(t.source,h.source)
 assert b.updates.isin([0,1]).all() and (b.end<=b.initial+1e-8).all()
 cols=t.filter(regex='^state|^pred|^ndt|^updates|^supported').columns
 same=(t[cols]==h[cols]).all(axis=1)
 assert same[b.chosen.cumsum()==0].all(),ds
 ns=t.stamp_ns.values;good,p,r=[m[:len(ns)] for m in truth(ds,np.loadtxt(src/'scans.tsv',usecols=0,dtype=np.int64))]
 def pose(a):return a.filter(regex='^state').values.reshape(-1,4,4)
 mat=pose(t);pos=mat[:,:3,3];rot=mat[:,:3,:3]
 valid=np.flatnonzero(good);j=valid[nearest(ns[valid],ns[valid]+10**9)]
 ok=(j>valid)&(abs(ns[j]-ns[valid]-10**9)<=60000000);i,j=valid[ok],j[ok]
 def motion(x,R):return np.einsum('nji,nj->ni',R[i],x[j]-x[i])
 e=np.linalg.norm(pos-p,axis=1);e[~good]=np.nan
 v=motion(pos,rot)-motion(p,r)
 refrot=Rotation.from_matrix(r[good].transpose(0,2,1)@rot[good]).as_rotvec()*180/np.pi
 loss=losses(ns[good],e[good])
 b['dataset']=ds;b['error']=e;b['same']=same;b['core_ms']=b.total_ms-b.load_ms
 scans.append(pd.concat([b,t.filter(regex='^pred|^state|^ndt')],axis=1))
 time=d.with_suffix('.time').read_text()
 wall=0
 for x in re.search(r'Elapsed .*?: (\S+)',time)[1].split(':'):wall=60*wall+float(x)
 for k in ['active_ms','core_ms','total_ms','match_ms']:
  x=b[k];cost.append([ds,k,x.mean(),x.median(),x.quantile(.95),x.max(),len(t)/wall,int(re.search(r'Maximum resident set size .*?: (\d+)',time)[1]),pd.read_csv(d/'stats').index_bytes[0]])
 rows.append([ds,len(t),len(valid),sum(b.weak==1),sum(b.chosen>0),sum(b.fine>0),b.ratio.min(),same.sum(),b.updates.sum(),b.input.mean(),b.hits.mean(),b.it.mean(),rms(e),rms(np.linalg.norm(v,axis=1)),np.nanmean(e),*np.nanpercentile(e,[50,95,100]),len(loss),sum(y-x for x,y in loss)/1e9,*np.sqrt(np.mean((pos[good]-p[good])**2,axis=0)),*np.sqrt(np.mean(refrot**2,axis=0))])
df=pd.DataFrame(rows,columns='dataset n pairs single chosen_frames fine_frames min_ratio identical updates input hits iterations ATE RPE mean median p95 maximum events duration x y z rx ry rz'.split())
import os;os.chdir('correction')
df.to_csv('EXPERIMENT_RESULTS.csv',index=False)
pd.DataFrame(cost,columns='dataset metric mean median p95 maximum wall_Hz RSS_KiB index_bytes'.split()).to_csv('RUNTIME_RESULTS.csv',index=False)
pd.concat(fix).to_csv('FIXED.csv',index=False)
pd.concat(scans).to_csv('TRAJECTORIES.csv.gz',index=False)
Path('logs.txt').write_text('\n'.join(logs))
ready=bool((df[df.dataset.isin(['FusionPortable','Boreas'])].fine_frames>=20).any())
Path('results.json').write_text(json.dumps(dict(short=json.loads(df.to_json(orient='records')),eligible=ready,full='NOT_RUN',ros='NOT_RUN',orin='NOT_RUN'),indent=2))
print(df.iloc[:,:14].round(4).to_string(index=False))
fig,ax=plt.subplots(3,2,figsize=(12,8),constrained_layout=True)
for panel,u in zip(ax.flat,scans):
 panel.plot(u.frame,u.ratio,label='Schur ratio')
 panel.axhline(.1,ls='--',color='black',label='weak cutoff')
 panel.set(title=u.dataset.iloc[0],xlabel='Scan',ylabel='Ratio',ylim=(0,1))
 q=panel.twinx();q.plot(u.frame,u.error,color='tab:red');q.set_ylabel('Error (m)',color='tab:red')
fig.savefig('windows.png',dpi=130)
