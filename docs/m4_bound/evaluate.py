from check import choice,parity
from pathlib import Path
import numpy as np,pandas as pd, json,re,gzip
from scipy.spatial.transform import Rotation
exec(Path('/home/jian/m4_split_ws/docs/m3_frozen_map_closure/evaluate.py').read_text().split('def iilabs_errors')[0])
OUT=Path('docs/m4_bound')
summ=[];timing=[];frames=[];logs=[];fig,axs=plt.subplots(4,3,figsize=(15,10),constrained_layout=True)
def rpe(t,p,R,q,S):
 i=np.arange(len(t))
 j=np.abs(t[:,None]+10**9-t).argmin(axis=1)
 ok=(j>i)&(abs(t[j]-t-10**9)<=60000000)
 i,j=i[ok],j[ok]
 def m(x,r):return np.einsum('nji,nj->ni',r[i],x[j]-x[i])
 return rms(np.linalg.norm(m(p,R)-m(q,S),axis=1))
for idx,site in enumerate(['shield','east','west','turn']):
 sh=site=='shield'
 for arm in 'ABC':
  root=RUN/'main'/('shield' if sh else 'iilabs')/arm
  a=pd.read_csv(root/('F.csv' if sh else site+'.csv'),float_precision='round_trip')
  a['site']=site;a['method']=arm
  assert a.corrections.isin([0,1]).all() and len(a)==[200,169,389,119][idx]
  if arm=='A':base=a.copy()
  assert np.array_equal(a.stamp_ns,base.stamp_ns)
  post=a[['x','y','z']].to_numpy();t=a.stamp_ns.to_numpy()
  rot=Rotation.from_quat(a[['qx','qy','qz','qw']]).as_matrix()
  if sh:
   a=shield_errors(a)
   good=a.axis_error_m.notna()
   assert good.sum()==52
   axis_e=a.axis_error_m[good];tr=rms(a.transverse_error_m[good])
   loss=loss_runs(a.time_s[good],axis_e)
   gt=(a[['ref_x','ref_y','ref_z']].values-translation)@rotation
   ax=rms(axis_e);rel=np.nan;ang=[np.nan]*3
  else:
   rf=pd.read_csv(ASSET/site/'reference.tsv',sep=r'\s+',header=None)
   assert np.array_equal(rf[0],t)
   rt=rf.iloc[:,2:].to_numpy().reshape(-1,4,4)
   gt=rt[:,:3,3];rr=rt[:,:3,:3]
   ang=np.sqrt(np.mean((Rotation.from_matrix(rr.transpose(0,2,1)@rot).as_rotvec()*180/np.pi)**2,axis=0))
   rel=rpe(t,post,rot,gt,rr);ax=tr=np.nan
   e=np.linalg.norm(post-gt,axis=1);ix=np.flatnonzero(e>.5)
   loss=[(t[h[0]]/1e9,t[h[-1]]/1e9) for h in np.split(ix,np.flatnonzero((np.diff(ix)>1)|(np.diff(t[ix])>200000000))+1) if len(h) and t[h[-1]]-t[h[0]]>=10**9]
  if arm=='A':
   parity(a,'/home/jian/m4_split_ws/run/main/shield/A/F.csv' if sh else '/home/jian/m2_native_ws/run/1/off/iilabs/'+site+'.csv')
   a['changed']=0
  else:
   z=choice(root)
   z=z[z.stamp_ns.isin(t)].reset_index(drop=True)
   assert np.array_equal(z.stamp_ns,t) and np.array_equal(z['hash'],a.selected_xyz_hash) and np.array_equal(z.hits,a.effective)
   for key in 'status dense_hits eligible coarse diff bad steps'.split():a[key]=z[key]
   a['changed']=(z['diff']>0).astype(int)
  if sh:a['move']=np.linalg.norm(a[['match_'+k for k in 'xyz']].values-a[['pred_'+k for k in 'xyz']].values,axis=1)
  a.changed=a.changed.fillna(0)
  a['error_3d_m']=np.linalg.norm(post-gt,axis=1)
  e=a.error_3d_m.dropna()
  a['budget_delta']=a.selected-base.selected
  frames.append(a)
  summ.append([site,arm,len(a),len(e),ax,tr,rms(e),rel,e.mean(),e.median(),e.quantile(.95),e.max(),len(loss),sum(y-x for x,y in loss),a.corrections.sum(),a.input.mean(),a.selected.mean(),a.effective.mean(),(z.coarse>0).sum() if arm!="A" else 0,a.changed.sum(),(a.budget_delta==0).sum(),a.budget_delta.abs().max(),*np.sqrt(np.nanmean((post-gt)**2,axis=0)),*ang])
  s=(root/'resource.txt').read_text()
  assert 'Exit status: 0' in s
  wall=0
  for v in re.search(r'Elapsed .*?: (\S+)',s)[1].split(':'):wall=wall*60+float(v)
  rss=int(re.search(r'Maximum resident set size .*?: (\d+)',s)[1])
  for k in ['core_ms','select_ms','match_ms','direction_ms']+(['callback_wall_ms'] if sh else []):
   v=a[k];timing.append([site,arm,k,v.mean(),v.median(),v.quantile(.95),v.max(),rss,wall,(200 if sh else 677)/wall])
  axs[idx,0].plot(a.x,a.y,label=arm)
  axs[idx,1].plot(a.frame[good] if sh else a.frame,axis_e if sh else e,label=arm)
  axs[idx,2].plot(a.frame,a.core_ms,label=arm,alpha=.75)
 for j,h in enumerate(['Map XY (m)','Signed axial error (m)' if sh else 'Position error (m)','Core time (ms)']):
  axs[idx,j].set_title(site+' | '+h);axs[idx,j].legend();axs[idx,j].grid(alpha=.15)
fig.savefig(OUT/'windows.png',dpi=125)
s=pd.DataFrame(summ,columns='site arm frames pairs axial transverse ATE RPE mean median p95 maximum events duration updates input selected effective joint_frames distinct_assignments same_budget max_budget_diff ex ey ez rx ry rz'.split())
c=pd.DataFrame(timing,columns='site arm metric mean median p95 max RSS_KiB process_s process_hz'.split())
s.to_csv(OUT/'EXPERIMENT_RESULTS.csv',index=False);c.to_csv(OUT/'RUNTIME_RESULTS.csv',index=False)
g=pd.concat(frames);g.to_csv(OUT/'TRAJECTORIES.csv.gz',index=False)
f=RUN/'fixed/shield/X'
z=choice(f)
base=pd.read_csv(f/'F.csv').iloc[[0,40,80,119,159,199]]
b=base[['frame','stamp_ns','match_x','match_y','match_z']].rename(columns=lambda s:s.replace('match_','')).assign(mode='A')
# Use actual map-frame matches for the driver and map-frame optimizer outputs for shadows.
fixed=pd.concat([b,z]).merge(base[['stamp_ns','pred_x','pred_y','pred_z']],on='stamp_ns')
fixed['move']=np.linalg.norm(fixed[['x','y','z']].values-fixed[['pred_x','pred_y','pred_z']].values,axis=1)
shield_errors(fixed).to_csv(OUT/'FIXED.csv',index=False)
print(s.iloc[:,:20].round(6).to_string(index=False))
print(c[c.metric=='core_ms'].round(4).to_string(index=False))
for arm in 'ABC':
 t=g[(g.method==arm)&(g.site=='shield')]
 print(arm,t.move.median(),(t.move<.001).sum())
 if arm!='A':
  m=t[t.coarse>0]
  print(m[['bad','steps','coarse','move']].median(),(m.bad>0).sum(),(m.move<.001).sum(),m.corrections.sum())
for site in ['east','west','turn']:
 def normal(arm):
  return g[(g.site==site)&(g.method==arm)]['x y z qx qy qz qw selected_xyz_hash corrections effective'.split()].reset_index(drop=True)
 assert normal('A').equals(normal('C')) and normal('A').equals(normal('B'))
fig,ax=plt.subplots(3,1,figsize=(11,7),sharex=True,constrained_layout=True)
for arm,label in zip('ABC',['F','Shuffle','Directional']):
 v=g[(g.method==arm)&(g.site=='shield')]
 ax[0].plot(v.frame,v.move*1000,label=label)
 ax[1].plot(v.frame,v.effective,label=label)
 if arm!='A':ax[2].plot(v.frame,v.bad,label=label)
ax[0].set_yscale('symlog',linthresh=.01)
for a,title in zip(ax,['Prediction to match (mm)','Effective matches (last linearization)','Support vetoes per scan']):
 a.grid(alpha=.25);a.legend();a.set_ylabel(title)
ax[2].set_xlabel('Shield1 scan (zero-based)')
fig.savefig(OUT/'guard.png',dpi=115)
