#!/usr/bin/env python3
import json
from pathlib import Path
import sys
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ARMS={"A":"Native NDT","B":"Serial MRNDT","C":"Voxel NDT","D":"MID NDT","E":"BIEVR HR","F":"BIEVR ID"}

def rms(x):
    return float(np.sqrt(np.mean(np.square(x))))

def segments(error,stamp):
    bad=np.flatnonzero(np.diff(np.r_[False,error,False]))
    return [(int(stamp[a]),int(stamp[b-1])) for a,b in bad.reshape(-1,2)
            if stamp[b-1]-stamp[a]>=2_000_000_000]

def rel_pairs(g,delta,tol):
    length=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(g,axis=0),axis=1))]
    stop=np.searchsorted(length,length+delta)
    start=np.arange(len(g))
    i=start[stop<len(g)]
    j=stop[stop<len(g)]
    valid=(length[j]-length[i]-delta)<=tol
    return i[valid],j[valid]

def stats(x):
    return [x.mean(),x.median(),x.quantile(.95),x.max()]

def main(work):
    out=work/'docs/m4_shield1_continuous'
    previous=work/'../shield1_mechanism_ws'
    transform=json.loads((previous/'docs/shield1_mechanism/FROZEN_REFERENCE_TRANSFORM.json').read_text())
    r=np.asarray(transform['rotation'])
    t=np.asarray(transform['translation'])
    m=pd.read_csv(previous/'docs/shield1_mechanism/FROZEN_MAP_RECEIPT.csv').iloc[0]
    axis=m[['axis_x','axis_y','axis_z']].to_numpy(float)
    axis/=np.linalg.norm(axis)
    a=r@axis
    methods={k:pd.read_csv(work/f'run/continuous/{k}.csv').set_index('stamp_ns',verify_integrity=True) for k in ARMS}
    targets=pd.read_csv(work/'run/frozen_reference_pairs.csv').set_index('stamp_ns',verify_integrity=True)

    for frame in methods.values(): targets=targets.loc[targets.index.intersection(frame.index)]
    g=targets[['ref_x','ref_y','ref_z']].to_numpy()
    pairs={d:rel_pairs(g,d,tol) for d,tol in ((1,.30),(10,.50))}
    stamp=targets.index.to_numpy()
    clock=(stamp-stamp[0])*1e-9
    error_rows=[]
    measurements=[]
    runtime=[]
    math=[]
    interp_report=[]
    fig,ax=plt.subplots(3,1,figsize=(10.8,9.2),layout='constrained')
    ax[0].plot(clock,(g-g[0])@a,label="MS60",color="black",linewidth=1.8)
    ax[0].set(ylabel="Projected travel (m)")
    ax[0].set_yscale("symlog",linthresh=20)
    ax[1].set(ylabel="Absolute axial error (m)",yscale="symlog")
    ax[2].set(xlabel="Time since first return reference (s)",ylabel="3D conditional position error (m)",yscale="symlog")
    full_rows=int(pd.read_csv(out/'REFERENCE_COVERAGE.csv').raw_return_scans_expected.iloc[0])
    gt=np.loadtxt('/home/jian/p64_r3_q11_r5_t12_ws/run/assets/Shield_tunnel1.txt')
    for k,frame in methods.items():
        source=frame.loc[targets.index]
        matched=source[['x','y','z']].to_numpy()@r.T+t
        e=matched-g
        ex=e@a
        e3=np.linalg.norm(e,axis=1)
        cross=np.linalg.norm(e-ex[:,None]*a,axis=1)
        lost=segments(abs(ex)>2.,stamp)
        row=dict(arm=k,method=ARMS[k],outputs=len(frame),reference_pairs=len(e3),
                 outputs_over_expected=len(frame)/full_rows, corrections=int(frame.corrections.sum()),
                 max_corrections=int(frame.corrections.max()),position_rmse_m=rms(e3),
                 position_p95_m=np.quantile(e3,.95),position_max_m=e3.max(),axial_rmse_m=rms(ex),
                 axial_p95_m=np.quantile(abs(ex),.95),axial_max_m=abs(ex).max(),conditional_cross_rmse_m=rms(cross),
                 sustained_axial_loss=len(lost),loss_first_s=(lost[0][0]-stamp[0])*1e-9 if lost else np.nan)
        test=frame.index.to_numpy(dtype=np.int64)*1e-9
        right=np.searchsorted(gt[:,0],test)
        allowed=(right>0)&(right<len(gt))
        right=np.clip(right,1,len(gt)-1)
        left=right-1
        dt=gt[right,0]-gt[left,0]
        allowed&=(dt>0)&(dt<=.40)
        w=((test[allowed]-gt[left[allowed],0])/dt[allowed])[:,None]
        gg=gt[left[allowed],1:4]*(1-w)+gt[right[allowed],1:4]*w
        pp=frame[['x','y','z']].to_numpy()[allowed]@r.T+t
        interp_report.append({'arm':k,'pairs':len(gg),'axial_rmse_m':rms((pp-gg)@a),'position_rmse_m':rms(np.linalg.norm(pp-gg,axis=1))})
        for d,(i,j) in pairs.items():
            ve=e[j]-e[i]
            row[f'rpe{d}_pairs']=len(i)
            row[f'rpe{d}_axis_rmse_m']=rms(ve@a)
            row[f'rpe{d}_position_rmse_m']=rms(np.linalg.norm(ve,axis=1))
        measurements.append(row)
        resid={'arm':k,'stamp_ns':stamp,'axial_signed_error_m':ex,'conditional_cross_m':cross,
               'conditional_position_m':e3,'axial_estimated_m':matched@a,'axial_reference_m':g@a}
        error_rows.append(pd.DataFrame(resid))
        ax[0].plot(clock,(matched-g[0])@a,label=k,linewidth=1)
        ax[1].plot(clock,abs(ex),label=k,linewidth=.9)
        ax[2].plot(clock,e3,label=k,linewidth=.9)
        f=frame[frame.leaves_initial>=0]
        runtime_metrics={
          'input_points':frame.input,'selected_points':frame.selected,
          'conversion_ms':frame.convert_ms,'imu_ms':frame.predict_ms,'deskew_ms':frame.deskew_ms,
          'selection_ms':frame.select_ms,'optimize_ms':frame.match_ms,'sampled_diagnostic_ms':f.ndt_probe_ms,
          'ukf_and_wrapper_ms':frame.ukf_wrapper_ms,'core_incl_sampled_diagnostics_ms':frame.core_ms,
          'core_excl_sampled_diagnostics_ms':frame.core_ms-frame.ndt_probe_ms,
          'callback_end_to_end_ms':frame.callback_wall_ms}
        for key,v in runtime_metrics.items():
            runtime.append(dict(arm=k,metric=key,samples=len(v),**dict(zip(('mean','median','p95','max'),stats(v)))))
        math.append({'arm':k,'diagnostic_frames':len(f),'optimization_iterations_median':frame[frame.iter>=0].iter.median(),
            'coarse_iterations_median':frame.coarse_iter.median(),'last_step_translation_median_m':frame[frame.iter>=0].last_step_m.median(),
            'initial_unique_valid_leaves_median':f.leaves_initial.median(),'end_unique_valid_leaves_median':f.leaves_final.median(),
            'median_association_changed_fraction':(f.association_changes/f.selected).median(),
            'median_endpoint_support_points':f.supported_endpoint.median(),
            'height_solver_effective_points_median':frame.effective.median() if k in 'EF' else np.nan,
            'median_normalized_gradient_norm_initial':(f.gradient0/f.selected).median(),
            'median_normalized_gradient_norm_final':(f.gradient1/f.selected).median()})
    assert all(x.corrections.between(0,1).all() for x in methods.values())
    assert methods['C'].selected.equals(methods['D'].selected)
    allstats=pd.DataFrame(measurements)
    baseline=allstats.iloc[0]
    ratios=allstats[['axial_rmse_m','rpe10_axis_rmse_m']]/baseline[['axial_rmse_m','rpe10_axis_rmse_m']].to_numpy()
    allstats['numeric_gate']=np.logical_and(ratios.min(axis=1)<=.8,ratios.max(axis=1)<=1.05)&(allstats.sustained_axial_loss<=baseline.sustained_axial_loss)
    allstats.to_csv(out/'CONTINUOUS_LOCALIZATION_RESULTS.csv',index=False,float_format='%.9g')
    pd.concat(error_rows).to_csv(out/'DIRECTIONAL_ERROR_RESULTS.csv',index=False,float_format='%.9g')
    pd.DataFrame(runtime).to_csv(out/'RUNTIME_RESULTS.csv',index=False,float_format='%.9g')
    pd.DataFrame(math).to_csv(out/'MATCHING_ITERATION_ANALYSIS.csv',index=False,float_format='%.9g')
    pd.DataFrame(interp_report).to_csv(out/'REFERENCE_INTERPOLATION_SENSITIVITY.csv',index=False,float_format='%.9g')
    coverage=pd.read_csv(out/'REFERENCE_COVERAGE.csv')
    coverage['shared_actual_reference_pairs']=len(targets)
    coverage.to_csv(out/'REFERENCE_COVERAGE.csv',index=False)
    ax[1].set_ylim(0,allstats.axial_max_m.max()*1.1)
    ax[2].set_ylim(0,allstats.position_max_m.max()*1.1)
    ax[0].legend(ncol=4)
    ax[1].legend(ncol=6)
    fig.savefig(out/'SHIELD1_CONTINUOUS_ERRORS.png',dpi=140)
    plt.close(fig)
    fig,ax=plt.subplots(figsize=(7.0,4.0),layout='constrained')
    ms=pd.DataFrame(runtime)
    for k,row in allstats.set_index('arm').iterrows():
        x=ms[(ms.arm==k)&(ms.metric=='core_excl_sampled_diagnostics_ms')]['median'].iloc[0]
        ax.scatter(x,row.axial_rmse_m)
        ax.annotate(k,(x,row.axial_rmse_m),xytext=(4,4),textcoords='offset points')
    ax.set(xlabel="Median core time per frame (ms)",ylabel="Conditional axial RMSE (m)")
    fig.savefig(out/'SHIELD1_ACCURACY_RUNTIME.png',dpi=140)
    plt.close(fig)

if __name__=='__main__':
    main(Path(sys.argv[1]).resolve())
