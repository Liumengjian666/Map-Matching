#!/usr/bin/env python3
"""Compare frozen-map A/B/F on the shared, previously associated reference positions."""
import json
from pathlib import Path
import sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

from evaluate import FORK, MAX_GAP_S
import importlib.util
old_spec = importlib.util.spec_from_file_location(
    'm4_previous_evaluate', Path(__file__).resolve().parent.parent/'m4_shield1_continuous/evaluate.py')
old = importlib.util.module_from_spec(old_spec)
old_spec.loader.exec_module(old)

def loss_runs(mask, stamps):
    runs=[]
    start=last=None
    for flag, t in zip(mask, stamps):
        if not flag or (last is not None and t-last>MAX_GAP_S*1e9):
            if start is not None and last-start>=2e9:
                runs.append((int(start),int(last)))
            start=last=None
        if flag:
            if start is None:
                start=t
            last=t
    if start is not None and last-start>=2e9:
        runs.append((int(start),int(last)))
    return runs

def main():
    run,out,ref,transform,receipt=map(Path,sys.argv[1:])
    model=json.loads(transform.read_text())
    R,d=np.array(model['rotation']),np.array(model['translation'])
    direction=pd.read_csv(receipt).iloc[0][['axis_x','axis_y','axis_z']].to_numpy(float)
    direction/=np.linalg.norm(direction)
    axis=R@direction
    data={arm: pd.read_csv(run/f'{arm}.csv').set_index('stamp_ns',verify_integrity=True) for arm in 'ABF'}
    manifest=pd.read_csv(run/'receipt.csv').iloc[0]
    assert all(len(data[arm])==manifest.test_outputs for arm in data)
    assert all(x.index.equals(data['A'].index) and x.corrections.between(0,1).all() for x in data.values())
    g=pd.read_csv(ref).set_index('stamp_ns',verify_integrity=True)
    ref_count=len(g)
    g=g.loc[g.index.intersection(data['A'].index)]
    xyz=g[['ref_x','ref_y','ref_z']].to_numpy()
    stamps=g.index.to_numpy()
    clock=(stamps-FORK)*1e-9
    pairs={delta:old.rel_pairs(xyz,delta,tol) for delta,tol in ((1,.30),(10,.50))}
    rows,errors,runtimes,events=[],[],[],[]
    baseline_loss=[]
    fig, axes=plt.subplots(3,1,figsize=(10,8),layout='constrained')
    axes[0].plot(clock,(xyz-xyz[0])@axis,'k',label='MS60')
    for arm,frame in data.items():
        matched=frame.loc[g.index]
        position=matched[['x','y','z']].to_numpy()@R.T+d
        diff=position-xyz
        axial=diff@axis
        absax=abs(axial)
        e3=np.linalg.norm(diff,axis=1)
        runs=loss_runs(absax>2,stamps)
        if arm=='A':
            baseline_loss=runs
        new_events=sum(not any(left<=begin and end<=right for left,right in baseline_loss)
                       for begin,end in runs)
        for start,end in runs:
            events.append(dict(arm=arm,start_s=(start-FORK)*1e-9,end_s=(end-FORK)*1e-9,
                sampled_duration_s=(end-start)*1e-9))
        errors.append(pd.DataFrame(dict(arm=arm,stamp_ns=stamps,elapsed_s=clock,axial_signed_error_m=axial,
            conditional_position_error_m=e3,axial_position_from_start_m=(position-xyz[0])@axis)))
        diagnostics=frame[frame.leaves_final>=0]
        submitted=frame.corrections.astype(bool)
        row=dict(arm=arm,scans=len(frame),raw_expected_scans=2875,output_fraction=len(frame)/2875,
            shared_reference_pairs=len(g),inherited_reference_pairs=ref_count,
            ax_rmse_m=old.rms(axial),ax_p95_m=np.percentile(absax,95),ax_max_m=absax.max(),
            position_rmse_m=old.rms(e3),position_p95_m=np.percentile(e3,95),position_max_m=e3.max(),
            severe_loss_runs=len(runs),new_severe_loss_runs_vs_A=new_events,first_severe_loss_s=(runs[0][0]-FORK)*1e-9 if runs else np.nan,
            severity_total_observed_s=sum((e-b)*1e-9 for b,e in runs),
            accepted_observation_fraction=submitted.mean(),
            effective_points_median=frame.effective.median() if arm=='F' else np.nan,
            native_diagnostic_samples=len(diagnostics),
            diagnostic_supported_source_median=diagnostics.supported_endpoint.median(),
            selected_points_median=frame.selected.median())
        for delta,(i,j) in pairs.items():
            err=diff[j]-diff[i]
            row[f'rpe{delta}_pair_count']=len(i)
            row[f'rpe{delta}_ax_rmse_m']=old.rms(err@axis)
            row[f'rpe{delta}_position_rmse_m']=old.rms(np.linalg.norm(err,axis=1))
        rows.append(row)
        # Accepted observation is a pipeline status. Also stratify by independently measured tracking
        # condition at the strict reference samples, so supported but incorrect matches remain visible.
        for path, split in [('all',frame),('map_update',frame[submitted]),
                            ('no_map_update',frame[~submitted]),
                            ('strict_ax_le_2m',matched[absax<=2]),('strict_ax_gt_2m',matched[absax>2])]:
            if not len(split):
                continue
            for metric, vals in {'core':split.core_ms,'e2e_callback':split.callback_wall_ms,
                    'select':split.select_ms,'match':split.match_ms,'pred':split.predict_ms,
                    'deskew':split.deskew_ms}.items():
                avg,median,p95,mx=old.stats(vals)
                runtimes.append(dict(arm=arm,stratum=path,metric=metric,scans=len(vals),
                    mean_ms=avg,median_ms=median,p95_ms=p95,max_ms=mx))
        axes[0].plot(clock,(position-xyz[0])@axis,label=arm)
        axes[1].plot(clock,absax,label=arm)
        axes[2].plot(clock,e3,label=arm)
        frame.loc[:,['x','y','z','qx','qy','qz','qw']].to_csv(out/f'TRAJECTORY_{arm}.csv.gz',
            compression={'method':'gzip','mtime':0},float_format='%.10g')
    result=pd.DataFrame(rows)
    ratios=result[['ax_rmse_m','rpe10_ax_rmse_m']]/result.iloc[0][['ax_rmse_m','rpe10_ax_rmse_m']].to_numpy(float)
    result['numeric_20pct_and_5pct']=((ratios.min(axis=1)<=.8)&(ratios.max(axis=1)<=1.05))
    result['no_new_severe_loss_vs_A']=result.new_severe_loss_runs_vs_A==0
    result['no_severe_loss']=result.severe_loss_runs==0
    result.to_csv(out/'CONTINUOUS_LOCALIZATION_RESULTS.csv',index=False,float_format='%.10g')
    pd.concat(errors).to_csv(out/'DIRECTIONAL_ERROR_RESULTS.csv',index=False,float_format='%.10g')
    pd.DataFrame(runtimes).to_csv(out/'CONTINUOUS_RUNTIME_RESULTS.csv',index=False,float_format='%.10g')
    pd.DataFrame(events,columns=['arm','start_s','end_s','sampled_duration_s']).to_csv(
        out/'TRACKING_LOSS_INTERVALS.csv',index=False,float_format='%.10g')
    axes[0].set(ylabel='Axial motion (m)')
    axes[1].axhline(2,color='gray',ls=':',label='2 m')
    axes[1].set(ylabel='Axial absolute error (m)',yscale='symlog')
    axes[2].set(ylabel='Conditional position error (m)',xlabel='Return time (s)',yscale='symlog')
    for plot in axes:
        plot.legend()
    fig.savefig(out/'CONTINUOUS_LOCALIZATION.png',dpi=140)
    print(result.to_string(index=False))
if __name__=='__main__':
    main()
