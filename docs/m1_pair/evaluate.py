from check import budget,parity,arms
from pathlib import Path
import numpy as np,pandas as pd, json,re,gzip
from scipy.spatial.transform import Rotation
exec(Path('/home/jian/m4_split_ws/docs/m3_frozen_map_closure/evaluate.py').read_text().split('def iilabs_errors')[0])
OUT=Path('docs/m1_pair')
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
 for arm in ['A']+arms:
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
   a['pool']=a.selected
   a['extra_ms']=0.
  else:
   z=budget(root)
   z=z[z.stamp_ns.isin(t)].reset_index(drop=True)
   assert np.array_equal(z.stamp_ns,t) and np.array_equal(z.kept,a.selected) and (z.arm==arm).all()
   for key in 'pool dense dense_kept digest extra_ms'.split():a[key]=z[key]
   if sh:assert np.array_equal(z.dense_kept,a.selected_fine)
  a['error_3d_m']=np.linalg.norm(post-gt,axis=1)
  e=a.error_3d_m.dropna()
  a['budget_delta']=a.selected-base.selected
  frames.append(a)
  summ.append([site,arm,len(a),len(e),ax,tr,rms(e),rel,e.mean(),e.median(),e.quantile(.95),e.max(),len(loss),sum(y-x for x,y in loss),a.corrections.sum(),a.input.mean(),a.selected.mean(),a.effective.mean(),a.pool.sum(),a.selected.sum(),1-a.selected.sum()/a.pool.sum(),1-a.selected.sum()/base.selected.sum(),*np.sqrt(np.nanmean((post-gt)**2,axis=0)),*ang])
  s=(root/'resource.txt').read_text()
  assert 'Exit status: 0' in s
  wall=0
  for v in re.search(r'Elapsed .*?: (\S+)',s)[1].split(':'):wall=wall*60+float(v)
  rss=int(re.search(r'Maximum resident set size .*?: (\d+)',s)[1])
  for k in ['core_ms','select_ms','match_ms','extra_ms']+(['callback_wall_ms'] if sh else []):
   v=a[k];timing.append([site,arm,k,v.mean(),v.median(),v.quantile(.95),v.max(),rss,wall,(200 if sh else 677)/wall])
  axs[idx,0].plot(a.x,a.y,label=arm)
  axs[idx,1].plot(a.frame[good] if sh else a.frame,axis_e if sh else e,label=arm)
  axs[idx,2].plot(a.frame,a.core_ms,label=arm,alpha=.75)
 for j,h in enumerate(['Map XY (m)','Signed axial error (m)' if sh else 'Position error (m)','Core time (ms)']):
  axs[idx,j].set_title(site+' | '+h);axs[idx,j].legend(fontsize=6,ncol=2);axs[idx,j].grid(alpha=.15)
fig.savefig(OUT/'windows.png',dpi=125)
s=pd.DataFrame(summ,columns='site arm frames pairs axial transverse ATE RPE mean median p95 maximum events duration updates input selected effective id_total used_total cut_own cut_vs_A ex ey ez rx ry rz'.split())
c=pd.DataFrame(timing,columns='site arm metric mean median p95 max RSS_KiB process_s process_hz'.split())
s.to_csv(OUT/'EXPERIMENT_RESULTS.csv',index=False);c.to_csv(OUT/'RUNTIME_RESULTS.csv',index=False)
g=pd.concat(frames);g.to_csv(OUT/'TRAJECTORIES.csv.gz',index=False)
p=RUN/'fixed/shield/X'
a=pd.read_csv(p/'F.csv',float_precision='round_trip').iloc[[0,40,80,119,159,199]]
b=a[['frame','stamp_ns','match_x','match_y','match_z','effective','selected']].rename(columns=lambda s:s.replace('match_','').replace('selected','kept')).assign(arm='A')
f=shield_errors(pd.concat([b,budget(p,True)]))
f.to_csv(OUT/'FIXED.csv',index=False)
q=s.set_index(['site','arm'])
rt=c[c.metric=='core_ms'].set_index(['site','arm'])
tests=[];wins=[]
for site in s.site.unique():
 base=q.loc[site,'A'];cost=rt.loc[site,'A']
 for arm in arms:
  h=q.loc[site,arm];r=rt.loc[site,arm]
  sh=site=='shield'
  acc=(h.ATE<=base.ATE*1.05 and (h.axial<=base.axial*1.05 if sh else h.RPE<=base.RPE*1.05) and h.events==0)
  speed=r['median']<=cost['median']*.7 and r.p95<=cost.p95*1.05
  tests.append([site,arm,h.cut_own,h.cut_vs_A,h.ATE/base.ATE-1,(h.axial/base.axial if sh else h.RPE/base.RPE)-1,1-r['median']/cost['median'],r.p95/cost.p95-1,acc,speed,h.cut_own>=.5,h.cut_vs_A>=.5])
  if sh and arm.startswith('P'):
   other='R'+arm[1:]
   v=q.loc[site,other];t=rt.loc[site,other]
   ax=h.axial/v.axial;xyz=h.ATE/v.ATE;med=r['median']/t['median']
   wins.append([arm,ax-1,xyz-1,med-1,(ax<=.8 and xyz<=1.05 and med<=1.05) or (med<=.8 and ax<=1.05 and xyz<=1.05)])
t=pd.DataFrame(tests,columns='site arm cut_own cut_vs_A ATE_delta axial_or_RPE_delta saving p95_delta accuracy speed budget actual_half_vs_A'.split())
w=pd.DataFrame(wins,columns='arm axial_delta xyz_delta median_delta win'.split())
t.to_csv(OUT/'GATES.csv',index=False);w.to_csv(OUT/'RANDOM_CONTROL.csv',index=False)
z=t[t.arm.str.startswith('P')]
assert len(g)==6139 and len(z)==12
verdict=dict(development='PASS',formal_frames=len(g),own_half=bool(z.budget.all()),vs_A_half=bool(z.actual_half_vs_A.all()),accuracy=bool(z.accuracy.all()),cost=bool(z.speed.all()),wins=int(w.win.sum()),full='NOT_RUN',ros1='NOT_RUN',orin='NOT_RUN')
verdict['status']='PASS' if verdict['own_half'] and verdict['accuracy'] and verdict['cost'] and verdict['wins']>=2 else 'FAIL'
(OUT/'results.json').write_text(json.dumps(verdict,indent=2)+'\n')
print(verdict);print(z.round(4).to_string(index=False));print(w.round(4).to_string(index=False))
fig,axes=plt.subplots(2,2,figsize=(11,7),constrained_layout=True)
for site,ax in zip(s.site.unique(),axes.flat):
 for arm in ['A']+arms:
  u=q.loc[site,arm];r=rt.loc[site,arm]
  ax.scatter(r['median'],u.axial if site=='shield' else u.ATE,label=arm)
 ax.set_title(site);ax.legend(fontsize=7,ncol=3);ax.grid(alpha=.2)
 ax.set_xlabel('Core median (ms)');ax.set_ylabel('Axial RMSE (m)' if site=='shield' else 'ATE (m)')
fig.savefig(OUT/'tradeoff.png',dpi=130)
