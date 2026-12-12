from pathlib import Path
import numpy as np,pandas as pd,json,re
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import sys
w=Path("records" if "--archive" in sys.argv else "../../run")
x=pd.read_csv(w/'offline.csv')
poses=[a+str(i)+str(j) for a in 'cf' for i in range(4) for j in range(4)]
out=[]
for ds in x.ds.unique():
 rows=[s.split()[1:] for s in (w/(ds+'.out')).read_text().splitlines() if s.startswith('R7 ')]
 y=pd.DataFrame(rows,columns='frame actual coarse fine iter step ok p1 p05 probe_ms opt_ms fine_ms'.split()+poses).astype(float)
 y['ds']=ds
 y['peak_KiB']=int(re.search(r'Maximum resident set size .*?: (\d+)',(w/(ds+'.time')).read_text())[1])
 out.append(y)
z=x.merge(pd.concat(out),on=['ds','frame'],validate='1:1')
assert len(z)==len(x)==253
for a,b in zip(['actual','coarse','fine','iter','step'],['input','n1','n05','it','delta']):
 print(a,(z[a]-z[b]).abs().max(),(z[a]!=z[b]).sum())
 assert np.allclose(z[a],z[b],rtol=0,atol=1e-5)
assert z.ok.all()
for a in 'cf':
 z['e'+a]=np.linalg.norm(z[[a+'03',a+'13',a+'23']].values-z[['x','y','z']].values,axis=1)
z.loc[~z.valid,['ec','ef','x','y','z']]=np.nan
z['G']=z.ec**2-z.ef**2
z['label']=np.select([~z.valid,z.ec-z.ef>z.floor,z.ef-z.ec>z.floor],['missing','positive','negative'],'uncertain')
z['D']=(2*z.p1<1024)&(2*z.p05>1024)&(z.p05>=250)
assert min(z.actual)>=1024
z.to_csv('SAME_STATE_FINE_TERMINALS.csv',index=False)
scopes={ds:g for ds,g in z[z.main==1].groupby('ds')}
scopes['late']=z[z.late==1]
def gain(g):
 return 1-np.linalg.norm(g.ef)/np.linalg.norm(g.ec) if len(g) and np.linalg.norm(g.ec)>0 else np.nan
def stats(name,block,h):
 g=h[h.valid]; d=g[g.D]; c=g.label.value_counts()
 return dict(scope=name,block=block,n=len(h),refs=len(g),rmse_c=np.sqrt((g.ec**2).mean()),rmse_f=np.sqrt((g.ef**2).mean()),gain=gain(g),net=g.G.sum(min_count=1),without_best=gain(g.drop(g.G.idxmax())) if len(g)>1 else None,positive=c.get('positive',0),negative=c.get('negative',0),uncertain=c.get('uncertain',0),D_all=int(h.D.sum()),D_valid=len(d),D_pos=sum(d.label=='positive'),D_neg=sum(d.label=='negative'),D_net=d.G.sum(min_count=1),D_off_net=g[~g.D].G.sum(min_count=1),step_rho=g.step.corr(g.G,method='spearman') if len(g)>2 else None)
res=[];rt=[];passed=[]
for name,h in scopes.items():
 q=stats(name,0,h)
 b=h.block if name!='late' else np.minimum(4,1+((h.t-h.t.min())*4/(h.t.max()-h.t.min())).astype(int))
 blocks=[stats(name,k,h[b==k]) for k in range(1,5)]
 q['positive_blocks']=sum(i['net']>0 for i in blocks)
 res.extend([q]+blocks)
 if name in ('Boreas','FusionPortable','Slippage') and q['gain']>=.1 and q['without_best']>=.1 and q['positive_blocks']>=2:passed.append(name)
 for col in ['opt_ms','fine_ms','probe_ms']:
  m=h[col];rt.append([name,col,len(m),m.mean(),m.median(),m.quantile(.95),m.max(),h.peak_KiB.max()])
s=pd.DataFrame(res)
for a in ['positive','negative','uncertain']:s[a+'_fraction']=s[a]/s.refs
s.to_csv('HELDOUT_BENEFIT_RESULTS.csv',index=False)
pd.DataFrame(rt,columns='scope metric n mean median p95 max process_peak_KiB'.split()).to_csv('RUNTIME_RESULTS.csv',index=False)
print(s[s.block==0].iloc[:,:18].to_string(index=False))
print(passed)
summary=dict(task='M4-R7',parent='cdf52dd3d974f7e4c1780359ad2a9804ea735de0',plan='ca241c6264fd68f68128e8aa29e66b406a13f1b1',calls=len(z),strict=int(z.valid.sum()),max_delta_difference_m=float((z.step-z.delta).abs().max()),qualified=passed,gate_A='PASS' if passed else 'FAIL',gate_B='NOT_RUN',gate_C='NOT_RUN',E='NOT_IMPLEMENTED',continuous='NOT_RUN',ros1='NOT_RUN',orin='NOT_RUN',data=json.loads(s[s.block==0].to_json(orient='records',double_precision=14)))
Path('results.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')
