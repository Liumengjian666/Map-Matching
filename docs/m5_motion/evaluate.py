#!/usr/bin/env python3
import json
from pathlib import Path
import sys
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

root=Path(sys.argv[1]).resolve()
out=root/'docs/m5_motion'
h_archive=Path('/home/jian/m4_frontend_ws/run')
run=root/'run'
frozen=Path('/home/jian/m4_handoff_ws/run/full')
ref=pd.read_csv(root/'docs/m4_state_handoff/FROZEN_REFERENCE_PAIRS.csv')
mechanism=Path('/home/jian/shield1_mechanism_ws/docs/shield1_mechanism')
record=json.loads((mechanism/'FROZEN_REFERENCE_TRANSFORM.json').read_text())
R,T=np.array(record['rotation']),np.array(record['translation'])
axis=pd.read_csv(mechanism/'FROZEN_MAP_RECEIPT.csv').iloc[0][['axis_x','axis_y','axis_z']].to_numpy(float)
axis=R@(axis/np.linalg.norm(axis))
FORK=1706671544699671788
f=pd.read_csv(frozen/'F.csv')
a=pd.read_csv(frozen/'A.csv')
b=pd.read_csv(frozen/'B.csv')
rows=[]; runtimes=[]; traces=[]; normal=[]; choices=[]; full=[]

def rms(x):
    return np.sqrt(np.mean(np.square(x)))

def events(errors,times):
    result=[]
    start=last=None
    for bad,t in zip(abs(errors)>2,times):
        if not bad or (last is not None and t-last>.65):
            if start is not None and last-start>=2:
                result.append((start,last))
            start=last=None
        if bad:
            if start is None:
                start=t
            last=t
    if start is not None and last-start>=2:
        result.append((start,last))
    return result

def axial(frame):
    frame=frame.merge(ref,on='stamp_ns',how='left',validate='one_to_one')
    e=frame[['x','y','z']].to_numpy()@R.T+T-frame[['ref_x','ref_y','ref_z']].to_numpy()
    frame['elapsed_s']=(frame.stamp_ns-FORK)*1e-9
    frame['axial_error_m']=e@axis
    frame['position_error_m']=np.linalg.norm(e,axis=1)
    return frame

def r10(g):
    q=g[['ref_x','ref_y','ref_z']].to_numpy()
    length=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(q,axis=0),axis=1))]
    stop=np.searchsorted(length,length+10)
    i=np.arange(len(g))[stop<len(g)]
    j=stop[stop<len(g)]
    ok=length[j]-length[i]<=10.50
    error=g.axial_error_m.to_numpy()
    return rms(error[j[ok]]-error[i[ok]]) if ok.any() else np.nan

def measured_time(case,arm,d):
    for group,x in [('all',d),('map_update',d[d.corrections>0]),('no_map_update',d[d.corrections==0])]:
        if x.empty:
            continue
        for key in ('core_ms','select_ms','match_ms','callback_wall_ms','h_screen_ms','h_validate_ms','k_info_ms','k_projection_ms','selected'):
            if key in x:
                t=x[key].dropna()
                if t.empty:
                    continue
                runtimes.append(dict(window=case,arm=arm,stratum=group,metric=key,n=len(t),mean=t.mean(),
                    median=t.median(),p95=t.quantile(.95),maximum=t.max()))

for run_name,case,low,high in [('early','early',0,200),('late','late',2524,2624),
                              ('v1_early','v1_early',0,200),('v1_late','v1_late',2524,2624),
                              ('full','full',0,2874)]:
    directory=run/run_name
    if not (directory/'receipt.csv').exists():
        continue
    k=pd.read_csv(directory/'K.csv')
    h=pd.read_csv(h_archive/('late' if 'late' in run_name else 'early')/'H.csv') if case!='full' else None
    evidence=f[(f.frame>=low)&(f.frame<high)]
    live_f=directory/'F.csv'
    comparator=pd.read_csv(live_f) if live_f.exists() else f
    for arm,source in ([('A',a),('B',b)] if case=='full' else [])+[('F',comparator)]+([('H',h)] if h is not None else [])+[('K',k)]:
        source=source[(source.frame>=low)&(source.frame<high)]
        np.testing.assert_array_equal(evidence.stamp_ns,source.stamp_ns)
        assert source.corrections.between(0,1).all()
        if arm=='F':
            keys=['x','y','z','qx','qy','qz','qw']
            np.testing.assert_array_equal(source[keys].to_numpy(),evidence[keys].to_numpy())
        if arm=='K':
            eligible=source.k_update.isin(['NATIVE_FULL','PROJECTED']).astype(int)
            np.testing.assert_array_equal(eligible,source.corrections)
        elif arm=='H':
            np.testing.assert_array_equal(source.h_result.ne('NO_RELIABLE_MAP').astype(int),source.corrections)
        frame=axial(source)
        frame['arm']=arm
        frame['window']=case
        g=frame[frame.axial_error_m.notna()]
        e=g.axial_error_m
        slip=events(e,g.elapsed_s)
        row=dict(window=case,arm=arm,scans=len(frame),pairs=len(g),axial_rmse_m=rms(e),
            abs_axial_p95_m=abs(e).quantile(.95),axial_rpe10_m=r10(g),position_rmse_m=rms(g.position_error_m),
            position_max_m=g.position_error_m.max(),loss_count=len(slip),
            first_loss_s=slip[0][0] if slip else np.nan,
            loss_duration_s=sum(j-i for i,j in slip),updates=int(frame.corrections.sum()),
            attempted_ndt=int(frame.h_attempt.eq('NDT').sum()) if arm in ('H','K') else 0,
            attempted_f=int(frame.h_attempt.eq('F').sum()) if arm in ('H','K') else len(frame) if arm=='F' else 0,
            accepted_ndt=int(frame.h_result.eq('NDT').sum()) if arm in ('H','K') else 0,
            accepted_f=int(frame.h_result.eq('F').sum()) if arm in ('H','K') else int(frame.corrections.sum()) if arm=='F' else 0,
            median_selected=frame.selected.median(), core_median_ms=frame.core_ms.median(),
            projected=int(frame.k_update.eq('PROJECTED').sum()) if arm=='K' else 0,
            refused_zero_rank=int(frame.k_update.eq('REJECT_ZERO_RANK').sum()) if arm=='K' else 0,
            native_full=int(frame.k_update.eq('NATIVE_FULL').sum()) if arm=='K' else 0)
        (full if case=='full' else rows).append(row)
        traces.append(frame)
        measured_time(case,arm,frame)
        if arm=='K':
            for state,items in frame.groupby(['h_attempt','k_rank','k_update']):
                choices.append(dict(window=case,arm=arm,matcher=state[0],rank=state[1],update=state[2],frames=len(items)))

fx=Path('/home/jian/p64_r3_q11_r5_t11_ws/run/assets')
for name in ('normal','v1_normal'):
    record=[]
    for area in ('east','west','turn'):
        p=run/name/f'{area}.csv'
        if not p.exists() or not (run/name/'resources.txt').exists() or (run/name/'resources.txt').stat().st_size==0 or not (run/name/'map_receipt.csv').exists():
            continue
        columns=['stamp_ns','offset_ns']+[f'p{k}' for k in range(16)]
        truth=pd.read_csv(fx/area/'reference.tsv',sep=r'\s+',header=None,names=columns)
        data=pd.concat([pd.read_csv(h_archive/'normal'/f'{area}.csv'),pd.read_csv(p)],ignore_index=True)
        data=data.merge(truth[['stamp_ns','p3','p7','p11']],on='stamp_ns',how='left',validate='many_to_one')
        data['error_m']=np.linalg.norm(data[['x','y','z']].to_numpy()-data[['p3','p7','p11']].to_numpy(),axis=1)
        data['area']=area
        data['variant']=name
        record.append(data)
    if not record:
        continue
    table=pd.concat(record)
    for area,data in [*table.groupby('area'),('combined',table)]:
        reference=data[data.arm=='A']
        ref_error=rms(reference.error_m.dropna())
        n=len(data[data.arm=='A'])
        for arm,g in data.groupby('arm'):
            np.testing.assert_array_equal(g.stamp_ns,reference.stamp_ns)
            e=g.error_m.dropna()
            rmse=rms(e)
            comparator={'K':'H','L':'J'}.get(arm,'A')
            target=rms(data[data.arm==comparator].error_m.dropna())
            lhs=g[['x','y','z','qx','qy','qz','qw']].to_numpy()
            rhs=data[data.arm==comparator][['x','y','z','qx','qy','qz','qw']].to_numpy()
            normal.append(dict(variant=name,area=area,arm=arm,frames=len(g),pairs=len(e),ate_rmse_m=rmse,
             comparator=comparator,delta_vs_same_config_pct=100*(rmse/target-1),
             identical_pose_frames=int(np.count_nonzero((lhs==rhs).all(axis=1))),
             ate_p95_m=e.quantile(.95),ate_max_m=e.max(),delta_pct=100*(rmse/ref_error-1),
             median_points=g.selected.median(),median_core_ms=g.core_ms.median(),core_p95_ms=g.core_ms.quantile(.95),
             updates=int(g.corrections.sum()),native_attempts=int(g.h_attempt.eq('NDT').sum()),
             fine_attempts=int(g.h_attempt.eq('F').sum()),fine_admissions=int(g.h_result.eq('F').sum()),
             m1_frames=int(g.h_m1_selected.gt(0).sum()),status='PASS' if len(g)==n and rmse<=1.05*ref_error and rmse<=1.05*target else 'FAIL'))
            measured_time(name+'_'+area,arm,g)
            if arm in ('K','L'):
                for state,items in g.groupby(['h_attempt','k_rank','k_update']):
                    choices.append(dict(window=name+'_'+area,arm=arm,matcher=state[0],rank=state[1],update=state[2],frames=len(items)))
    table.to_csv(out/(name.upper()+'_TRAJECTORY.csv.gz'),index=False,compression={'method':'gzip','mtime':0})

def save(data,file):
    pd.DataFrame(data).to_csv(out/file,index=False,float_format='%.10g')
save(rows,'SHORT_WINDOW_RESULTS.csv')
save(normal,'NORMAL_SCENE_REGRESSION.csv')
save(runtimes,'RUNTIME_RESULTS.csv')
save(choices,'OBSERVABLE_UPDATE_COUNTS.csv')
if full:
    save(full,'CONTINUOUS_LOCALIZATION_RESULTS.csv')
if traces:
    trace=pd.concat(traces,ignore_index=True)
    fixed=trace[trace.frame.isin([0,40,75,140,2524,2548,2557,2605])]
    keys=['window','arm','frame','elapsed_s','stamp_ns','pred_x','pred_y','pred_z','match_x','match_y','match_z',
          'x','y','z','pred_vx','pred_vy','pred_vz','vx','vy','vz','bax','bay','baz','bgx','bgy','bgz',
          'effective','axial_error_m','position_error_m','h_attempt','h_result','k_update','k_rank','k_support',
          'k_split','k_e0','k_e1','k_e2','k_e3','k_e4','k_e5','k_delta_p','k_delta_v','k_delta_ba','k_delta_bg',
          'k_weak_tx','k_weak_ty','k_weak_tz','k_retained','k_removed','k_f_would_update','same_state_f_dpos','same_state_f_dvel','same_state_f_dba','same_state_f_dbg']
    fixed.reindex(columns=keys).to_csv(out/'EIGHT_FRAME_DIAGNOSTICS.csv',index=False,float_format='%.10g')
    trace.to_csv(out/'SHIELD1_TRACE.csv.gz',index=False,compression={'method':'gzip','mtime':0})
    fig,ax=plt.subplots(2,2,figsize=(11,6),layout='constrained')
    for plot,key in zip(ax.flat,('v1_early','early','v1_late','late')):
        for arm,t in trace[(trace.window==key)&trace.axial_error_m.notna()].groupby('arm'):
            plot.plot(t.elapsed_s,t.axial_error_m,'.-',label=arm)
        plot.set(title=key,ylabel='Axial error (m)')
        plot.set_xlabel('Seconds from Shield1 return fork')
        if plot.get_lines():
            plot.legend()
    fig.savefig(out/'SHIELD1_SHORT_WINDOWS.png',dpi=150)
print(pd.DataFrame(rows).to_string(index=False))
print(pd.DataFrame(normal).to_string(index=False))
if full:
    print(pd.DataFrame(full).to_string(index=False))
