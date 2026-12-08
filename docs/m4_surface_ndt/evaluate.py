#!/usr/bin/env python3
"""Use the frozen time/reference contract to score paired endpoints and causal windows."""
import json
from pathlib import Path
import sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

root=Path(sys.argv[1]).resolve()
out=root/'docs/m4_surface_ndt'
run=root/'run'
base=root/'docs/m4_state_handoff'
mechanism=Path('/home/jian/shield1_mechanism_ws/docs/shield1_mechanism')
ref=pd.read_csv(base/'FROZEN_REFERENCE_PAIRS.csv')
transform=json.loads((mechanism/'FROZEN_REFERENCE_TRANSFORM.json').read_text())
R,t=np.array(transform['rotation']),np.array(transform['translation'])
axis=pd.read_csv(mechanism/'FROZEN_MAP_RECEIPT.csv').iloc[0][['axis_x','axis_y','axis_z']].to_numpy(float)
axis/=np.linalg.norm(axis)
ref_axis=R@axis

def rms(x):
    return np.sqrt(np.mean(np.square(x)))

def join(table):
    frame=table.merge(ref,on='stamp_ns',how='left',validate='many_to_one')
    e=frame[['x','y','z']].to_numpy()@R.T+t-frame[['ref_x','ref_y','ref_z']].to_numpy()
    frame['axial_error_m']=e@ref_axis
    frame['conditional_position_error_m']=np.linalg.norm(e,axis=1)
    frame['conditional_transverse_error_m']=np.linalg.norm(e-(e@ref_axis)[:,None]*ref_axis,axis=1)
    return frame

def relative_10m(g,error):
    length=np.r_[0,np.cumsum(np.linalg.norm(np.diff(g,axis=0),axis=1))]
    where=np.searchsorted(length,length+10)
    i=np.flatnonzero(where<len(g))
    j=where[i]
    keep=length[j]-length[i]<=10.5
    return rms(error[j[keep]]-error[i[keep]]) if keep.any() else np.nan

def loss_runs(error,ts):
    runs=[]
    start=last=None
    for bad,time in zip(abs(error)>2,ts):
        if not bad or (last is not None and time-last>.65):
            if start is not None and last-start>=2:
                runs.append((start,last))
            start=last=None
        if bad:
            if start is None:
                start=time
            last=time
    if start is not None and last-start>=2:
        runs.append((start,last))
    return runs

fixed=join(pd.read_csv(run/'late/fixed_raw.csv'))
fixed['axial_update_m']=(fixed[['x','y','z']].to_numpy()-fixed[['seed_x','seed_y','seed_z']].to_numpy())@axis
fixed['normal_update_m']=np.linalg.norm(fixed[['x','y','z']].to_numpy()-
    fixed[['seed_x','seed_y','seed_z']].to_numpy()-fixed.axial_update_m.to_numpy()[:,None]*axis,axis=1)
assert fixed.frame.nunique()==12
assert fixed[fixed.arm=='D'].selected.tolist()==fixed[fixed.arm=='F'].selected.tolist()==fixed[fixed.arm=='G'].selected.tolist()
fixed.to_csv(out/'COMMON_STATE_REGISTRATION_RESULTS.csv',index=False,float_format='%.10g')

profiles=pd.read_csv(run/'geometry/profile_raw.csv')
profiles['native_error_norm']=abs(profiles.native-profiles.coarse_native_cpp)/np.maximum(abs(profiles.coarse_native_cpp),1)
profiles.to_csv(out/'OBJECTIVE_PROFILE_RESULTS.csv',index=False,float_format='%.10g')
assert profiles.native_error_norm.max()<1e-5,profiles.native_error_norm.max()
trials=pd.read_csv(run/'late/trials_raw.csv')
assert ((trials[trials.accepted==1].actual_improvement>0)&(trials[trials.accepted==1].guarded_improvement>0)).all()
trials.to_csv(out/'LINE_SEARCH_TRIAL_RESULTS.csv',index=False,float_format='%.10g')

frozen=pd.read_csv('/home/jian/m4_handoff_ws/run/full/A.csv')
native=pd.read_csv(run/'native/A.csv')
np.testing.assert_array_equal(frozen.stamp_ns.iloc[:len(native)],native.stamp_ns)
cols=['x','y','z','qx','qy','qz','qw','corrections']
np.testing.assert_allclose(frozen[cols].iloc[:len(native)],native[cols],atol=1e-7,rtol=0)
pd.DataFrame([dict(frames=len(native),max_pose_component_difference=np.max(abs(frozen[cols].iloc[:len(native)].to_numpy()-native[cols].to_numpy())),
    max_native_score_relative_difference=profiles.native_error_norm.max(),
    accepted_trial_count=int(trials.accepted.sum()),support_guard_rejects=int(((trials.actual_improvement>0)&(trials.accepted==0)).sum()))]).to_csv(
        out/'NATIVE_EQUIVALENCE_RESULTS.csv',index=False)

rows=[];runtime=[];traces=[]
for case,methods,a,b in [('early','FGV',0,200),('late','FDGV',2524,2624),('repair_early','FG',0,200),('repair_late','FG',2524,2624),('full','G',0,2874)]:
    directory=run/case
    if not (directory/'receipt.csv').exists():
        continue
    for arm in methods:
        f=pd.read_csv(directory/f'{arm}.csv')
        f=f[(f.frame>=a)&(f.frame<b)]
        f=join(f)
        f['arm']=arm
        f['window']=case
        f['elapsed_s']=(f.stamp_ns-1706671544699671788)*1e-9
        good=f[f.axial_error_m.notna()]
        losses=loss_runs(good.axial_error_m.to_numpy(),good.elapsed_s.to_numpy())
        error=good.axial_error_m
        rows.append(dict(window=case,arm=arm,output=len(f),pairs=len(good),ax_rmse_m=rms(error),ax_p95_m=abs(error).quantile(.95),
             rel10_ax_rmse_m=relative_10m(good[['ref_x','ref_y','ref_z']].to_numpy(),error.to_numpy()),
             position_rmse_m=rms(good.conditional_position_error_m),
             position_max_m=good.conditional_position_error_m.max(),
             severe_loss_runs=len(losses),first_severe_loss_s=losses[0][0] if losses else np.nan,
             sampled_severe_duration_s=sum(end-start for start,end in losses),
             median_replacements=f.replaces_final.median(),median_match_ms=f.match_ms.median(),
             median_core_ms=f.core_ms.median(),median_points=f.selected.median(),corrections=int(f.corrections.sum())))
        traces.append(f)
        for path,data in [('all',f),('reference_axial_le_2m',good[abs(error)<=2]),('no_update',f[f.corrections==0]),
                          ('reference_axial_gt_2m',good[abs(error)>2])]:
            if len(data)==0:
                continue
            for m in ('match_ms','select_ms','core_ms','callback_wall_ms','coarse_queries','fine_queries','iter','selected'):
                vals=data[m]
                runtime.append(dict(window=case,arm=arm,stratum=path,metric=m,samples=len(vals),mean=vals.mean(),
                    median=vals.median(),p95=vals.quantile(.95),maximum=vals.max()))
pd.DataFrame(rows).to_csv(out/'SHORT_WINDOW_RESULTS.csv',index=False,float_format='%.10g')
pd.DataFrame(runtime).to_csv(out/'RUNTIME_RESULTS.csv',index=False,float_format='%.10g')
all_traces=pd.concat(traces)
all_traces.to_csv(out/'SHIELD1_WINDOW_TRACES.csv.gz',index=False,compression={'method':'gzip','mtime':0},float_format='%.12g')
print(pd.DataFrame(rows).to_string(index=False))
fig,axs=plt.subplots(2,2,figsize=(12,7),layout='constrained')
for row,frame in zip(axs, (75,2548)):
    cases=profiles[profiles.frame==frame]
    for key,label in [('native','Native rescored'),('replaced_reward','G reassociated'),('fixed_score','G fixed associations')]:
        score=cases[key]
        row[0].plot(cases.shift_m,score-score[cases.shift_m==0].iloc[0],'.-',label=label)
    for key in ['coarse_support','fine_valid','replacements']:
        row[1].plot(cases.shift_m,cases[key],'.-',label=key)
    row[0].set(ylabel='Reward change',title=f'Shield1 frame {frame}')
    row[1].set(ylabel='Source points by support')
    for a in row:
        a.legend()
        a.set_xlabel('Axial displacement from causal F prediction (m)')
fig.savefig(out/'OBJECTIVE_PROFILES.png',dpi=150)
fig,axs=plt.subplots(2,2,figsize=(12,7),layout='constrained')
for row,case in zip(axs,('early','late')):
    for arm,f in all_traces[all_traces.window==case].groupby('arm'):
        g=f[f.axial_error_m.notna()]
        row[0].plot(g.elapsed_s,g.axial_error_m,'.-',label=arm)
        row[1].plot(g.elapsed_s,g.conditional_position_error_m,'.-',label=arm)
    row[0].set(ylabel='Axial error (m)',title=case)
    row[1].set(ylabel='Conditional position error (m)')
    for a in row:
        a.legend()
        a.set_xlabel('Return time (s)')
fig.savefig(out/'WINDOW_TRACKING.png',dpi=150)
