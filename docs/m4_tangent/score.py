import sys,json,shutil
from pathlib import Path
import numpy as np,pandas as pd
h=Path.home()/'m4_handoff_ws'
src=h/'docs/m4_state_handoff'
d=Path.home()/'shield1_mechanism_ws/docs/shield1_mechanism'
r=Path('../../run').resolve()
out=Path('archive');out.mkdir(exist_ok=True)
inputs=r/'eval';inputs.mkdir(exist_ok=True)
for arm in ['A','B','F','Off']:
 f=inputs/(arm+'.csv')
 if not f.exists():f.symlink_to(h/'run/full'/f.name if arm!='Off' else r/'full/F.csv')
assert (r/'full/receipt.csv').read_bytes()==(h/'run/full/receipt.csv').read_bytes()
shutil.copy(r/'full/receipt.csv',inputs/'receipt.csv')
sys.path.insert(0,str(src))
file=src/'continuous_evaluate.py'
code=file.read_text().replace("for arm in 'ABF'","for arm in ['A','B','F','Off']").replace("if arm=='F' else np.nan","if arm in ['F','Off'] else np.nan")
sys.argv=list(map(str,[file,inputs,out,src/'FROZEN_REFERENCE_PAIRS.csv',d/'FROZEN_REFERENCE_TRANSFORM.json',d/'FROZEN_MAP_RECEIPT.csv']))
exec(compile(code,str(file),'exec'),{'__name__':'__main__','__file__':str(file)})
name='CONTINUOUS_LOCALIZATION_RESULTS.csv'
a=pd.read_csv(out/name,index_col=0)
pd.testing.assert_frame_equal(a.loc[['A','B','F']],pd.read_csv(src/name,index_col=0),check_dtype=False)
assert (a.shared_reference_pairs==676).all()
events=pd.read_csv(out/'TRACKING_LOSS_INTERVALS.csv')
off=events[events.arm=='Off']
new=sum(not ((off.start_s<=e.start_s)&(off.end_s>=e.end_s)).any() for e in events[events.arm=='F'].itertuples())
metrics=['ax_rmse_m','rpe10_ax_rmse_m','severity_total_observed_s','position_rmse_m']
ratios=a.loc['F',metrics].astype(float)/a.loc['Off',metrics].astype(float)
passed=a.loc['Off','first_severe_loss_s']<20 and not any(events[events.arm=='F'].start_s<20) and (ratios.iloc[:3]<=.8).all() and ratios.iloc[3]<=1.05 and not new
summary={'support_hypothesis':bool(passed),'F_over_Off':ratios.to_dict(),'F_new_events':new}
import matplotlib.pyplot as plt
fig,axs=plt.subplots(3,1,figsize=(10,8),layout='constrained')
errors=pd.read_csv(out/'DIRECTIONAL_ERROR_RESULTS.csv')
rows=[]
for arm in ['F','Off']:
 x=pd.read_csv(inputs/(arm+'.csv'))
 if arm=='Off':
  cols='stamp_ns input selected effective corrections pred_x pred_y pred_z x y z qx qy qz qw match_x match_y match_z'.split()
  assert x[cols][:20].equals(pd.read_csv(r/'off/F.csv')[cols])
 assert np.isfinite(x['x y z qx qy qz qw'.split()]).all().all()
 x.to_csv(out/(arm+'.csv.gz'),index=False,compression=dict(method='gzip',mtime=0))
 e=errors[errors.arm==arm]
 axs[0].plot(e.elapsed_s,abs(e.axial_signed_error_m),label=arm)
 t=(x.stamp_ns-x.stamp_ns[0])*1e-9
 axs[1].plot(t,x.selected,label=arm)
 axs[2].plot(t,x.effective,label=arm)
 for label,y in [('first20',x[:200]),('remainder',x[200:]),('all',x)]:
  z=e[e.stamp_ns.isin(y.stamp_ns)]
  rows.append(dict(arm=arm,interval=label,n=len(y),pairs=len(z),rmse=np.sqrt(np.mean(z.axial_signed_error_m**2)),updates=y.corrections.sum(),input_mean=y.input.mean(),selected_mean=y.selected.mean(),fine_mean=y.selected_fine.mean(),effective_mean=y.effective.mean(),core_ms=y.core_ms.median(),p95_ms=y.core_ms.quantile(.95)))
axs[0].set_yscale('symlog',linthresh=2)
axs[0].axhline(2,color='black',ls=':')
for ax,title in zip(axs,['Absolute axial error (m)','ID input points','Last linearization support']):
 ax.set_ylabel(title);ax.legend();ax.grid(alpha=.2)
axs[-1].set_xlabel('Return time (s)')
fig.savefig(out/'feedback.png',dpi=135)
pd.DataFrame(rows).to_csv(out/'FEEDBACK.csv',index=False)
Path('results.json').write_text(json.dumps(summary,indent=2)+'\n')
