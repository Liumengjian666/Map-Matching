from check import choice
from pathlib import Path
import pandas as pd,numpy as np,json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
p=Path('run/fixed/shield/X')
out=Path('docs/m4_bound')
exec(Path('/home/jian/m4_split_ws/docs/m3_frozen_map_closure/evaluate.py').read_text().split('def iilabs_errors')[0])
def read(f,n):
 return pd.read_csv(p/f,names=n.split(),float_precision='round_trip')
a=pd.read_csv(p/'F.csv',float_precision='round_trip').iloc[[0,40,80,119,159,199]]
v=a[['frame','stamp_ns','match_x','match_y','match_z']].rename(columns=lambda s:s.replace('match_','')).assign(mode='A')
v['move']=np.linalg.norm(v[['x','y','z']].values-a[['pred_x','pred_y','pred_z']].values,axis=1)
z=choice(p).merge(read('end.csv','stamp_ns frame mode coarse terminal accepted initial final move'),validate='one_to_one')
assert len(z)==12 and (z.terminal*20>=z.coarse*19).all()
prev=pd.read_csv('docs/m4_keep/FIXED.csv',float_precision='round_trip')
assert np.array_equal(prev[prev['mode']=='C'].coarse.values,z[z['mode']=='C'].coarse.values)
# Reproduce prior pandas default parser only for the historical derived column.
hist=pd.read_csv(p/'F.csv').iloc[a.frame]
assert np.array_equal(prev[prev['mode']=='A'].move.values,np.linalg.norm(hist[['match_'+i for i in 'xyz']].values-hist[['pred_'+i for i in 'xyz']].values,axis=1))
t=read('steps.csv','frame mode n current support common shared penalty recovery fine old new predicted decision')
ok=t.decision=='accept'
assert ((t.loc[ok,'new']<t.loc[ok,'old']) & (t.shared[ok]>=0)&(20*t.support[ok]>=19*t.n[ok])&(t.predicted[ok]>0)).all()
assert np.allclose(t.old-t.new,t.shared-t.penalty+t.recovery+t.fine,atol=1e-12)
for row in z.itertuples():
 u=t[(t.frame==row.frame)&(t['mode']==row.mode)]
 assert len(u)==row.accepted+row.bad and (u.decision=='accept').sum()==row.accepted
 assert np.isclose(row.initial-row.final,(u.old-u.new)[u.decision=='accept'].sum(),atol=1e-10)
z['fraction_F']=z.move/z.frame.map(v.set_index('frame').move)
z['qualified']=(z.coarse>0)&(z.accepted>0)&(z.final<z.initial)&(z.fraction_F>=.5)
tot=int(z[z['mode']=='C'].qualified.sum())
print(z[['frame','mode','coarse','terminal','accepted','bad','move','fraction_F','qualified']].to_string(index=False))
print(pd.crosstab(t['mode'],t.decision))
u=shield_errors(pd.concat([v,z]))
u.to_csv(out/'FIXED.csv',index=False)
t.to_csv(out/'TRIALS.csv',index=False)
fig,axes=plt.subplots(2,1,figsize=(9,6),constrained_layout=True)
for i,(name,label) in enumerate(zip('ABC',['F','Shuffle','Directional'])):
 w=u[u['mode']==name]
 axes[0].bar(np.arange(6)+(i-1)*.24,1000*w.move,.24,label=label)
 if i:
  axes[1].bar(np.arange(6)+(i-1.5)*.35,w.initial-w.final,.35,label=label)
axes[0].scatter(np.arange(6),v.move*500,color='k',marker='_',s=300,label='Half F',zorder=5)
for ax,l in zip(axes,['Translation from prediction (mm)','Net decrease within each fit (m²)']):
 ax.set_xticks(np.arange(6));ax.set_xticklabels(list(v.frame));ax.set_ylabel(l);ax.legend()
fig.savefig(out/'fixed.png',dpi=140)
(out/'gate.json').write_text(json.dumps(dict(pass_count=tot,passed=tot>=4,fd_max=z.fd.max()),indent=2))
if tot>=4:Path('run/fixed.pass').touch()
