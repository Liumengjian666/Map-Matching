from verify import *
import re,gzip,json
exec(Path('docs/m3_frozen_map_closure/evaluate.py').read_text().split('def iilabs_errors')[0])
p=Path('run/main/shield/T')
f=shield_errors(pd.read_csv(p/'F.csv',float_precision='round_trip'))
j=read_joint(p)
f=f.merge(j.drop(columns=['frame','hash']),on='stamp_ns',how='left',validate='one_to_one')
f.to_csv(out/'TRAJECTORY.csv.gz',index=False)
a=pd.read_csv(old/'TRAJECTORIES.csv.gz',float_precision='round_trip').query("site=='shield'")
windows={k:a[a.method==k].reset_index(drop=True) for k in 'ABC'}
windows['T']=f
metrics=[];cost=[];blocks={}
res=(p/'resource.txt').read_text()
wall=0
for v in re.search(r'Elapsed .*?: (\S+)',res)[1].split(':'):wall=wall*60+float(v)
rss=int(re.search(r'Maximum resident set size .*?: (\d+)',res)[1])
fig,axs=plt.subplots(2,2,figsize=(12,7),constrained_layout=True)
for arm,z in windows.items():
 assert (z.stamp_ns==f.stamp_ns).all()
 assert (z.axis_error_m.notna()==f.axis_error_m.notna()).all()
 np.testing.assert_allclose(z[['ref_x','ref_y','ref_z']],f[['ref_x','ref_y','ref_z']],equal_nan=True,rtol=0,atol=1e-10)
 g=z.dropna(subset=['axis_error_m'])
 assert len(g)==52
 loss=loss_runs(g.time_s,g.axis_error_m)
 e=g.error_3d_m
 blocks[arm]=g.groupby(g.frame//50).axis_error_m.apply(rms)
 metrics.append([arm,len(z),len(g),rms(g.axis_error_m),rms(g.transverse_error_m),rms(e),e.mean(),e.median(),e.quantile(.95),e.max(),len(loss),sum(y-x for x,y in loss),z.corrections.sum(),z.input.mean(),z.selected.mean(),z.effective.mean(),g.axis_error_m.mean()])
 axs[0,0].plot(g.time_s,g.axis_error_m,'.-',label=arm)
 axs[0,1].plot(z.time_s,z.effective,label=arm)
 axs[1,0].plot(z.x,z.y,label=arm)
 axs[1,1].plot(z.time_s,z.core_ms,label=arm,alpha=.75)
for ax,title in zip(axs.flat,['Signed axial error (m) | 52 paired references','Effective points | full window','Map trajectory (x,y in m)','Core time (ms) | separate batches']):
 ax.set_title(title);ax.legend();ax.grid(alpha=.2);ax.set_xlabel('x (m)' if ax is axs[1,0] else 'Time (s)')
fig.savefig(out/'window.png',dpi=145)
stats=pd.DataFrame(metrics,columns='arm frames pairs axial transverse position mean median p95 maximum events duration updates input selected effective signed_axis'.split()).set_index('arm')
stats.to_csv(out/'EXPERIMENT_RESULTS.csv')
b=pd.DataFrame(blocks)
b['pairs']=g.groupby(g.frame//50).size()
b.to_csv(out/'BLOCKS.csv')
for k in ['core_ms','select_ms','match_ms','direction_ms','callback_wall_ms']:
 v=f[k];cost.append(['shield','T',k,v.mean(),v.median(),v.quantile(.95),v.max(),rss,wall,200/wall])
c=pd.read_csv(old/'RUNTIME_RESULTS.csv').query("site=='shield'")
c=pd.concat([c,pd.DataFrame(cost,columns=c.columns)])
c.to_csv(out/'RUNTIME_RESULTS.csv',index=False)
A,B,T=[stats.loc[k] for k in 'ABT']
gates=dict(active=j.submit.sum()>=20,relative_B=T.axial<=B.axial*.8,axial=T.axial<=A.axial*1.05,transverse=T.transverse<=A.transverse*1.05,position=T.position<=A.position*1.05,events=T.events<=A.events,blocks=(b['T']<b.B).sum()>=3)
record=dict(verdict='PASS' if all(gates.values()) else 'FAIL',gates={k:bool(v) for k,v in gates.items()},metrics=json.loads(stats.to_json(orient='index',double_precision=12)),calls=len(j),submissions=int(j.submit.sum()),steps=int(j.accepted.sum()),rejections=int(j.rejected.sum()),axis_drop_vs_B=float(1-T.axial/B.axial),change_vs_A=float(T.axial/A.axial-1),whole_route='NOT_RUN',ROS='NOT_RUN',Orin='NOT_RUN')
(out/'results.json').write_text(json.dumps(record,indent=2)+'\n')
with gzip.open(out/'LOGS.txt.gz','wb') as dest:
 for x in sorted(Path('run').rglob('*')):
  if x.name in ['joint.csv','resource.txt','run.log','build.log','receipt.csv','index.csv','common_state.txt','shield.directions.csv']:
   dest.write(str(x).encode()+b'\n'+x.read_bytes()+b'\n')
print(stats.round(6).to_string(),b,c[c.arm=='T'].round(4),gates,sep='\n')
print(j[['dense','ordinary','tries','accepted','rejected','iterations']].mean())
