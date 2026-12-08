"""Reference joins are offline only. All metrics use one DIFF-derived map frame."""
import json
from pathlib import Path
import re
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import rosbag
from scipy.spatial.transform import Rotation,Slerp

root=Path(sys.argv[1]).resolve()
run,out=root/'run',root/'docs/m8_final'
test=run/'test'
arms=['A','M1','C7','C19','C31','D','E']
manifest_path=Path('/home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_048_diff_map_formal_01/MAP_MANIFEST.json')
mf=json.loads(manifest_path.read_text())
wm,lb=(np.asarray(mf[k]) for k in ('T_map_world','T_base_lidar'))
observations=[]
with rosbag.Bag(str(run/'data/ref.bag')) as bag:
    for _, m,_ in bag.read_messages(topics=['/natnet_ros/eve/pose']):
        assert m.header.frame_id=='world'
        p,q=m.pose.position,m.pose.orientation
        observations.append((m.header.stamp.to_nsec(),[p.x,p.y,p.z],[q.x,q.y,q.z,q.w]))
stamps,p,q=zip(*observations)
stamps=np.asarray(stamps,dtype=np.int64)
assert (np.diff(stamps)>0).all()
offset=int(stamps[0])
reference_time=(stamps-offset)*1e-9
orientations=Slerp(reference_time,Rotation.from_quat(q))
expected=np.loadtxt(run/'slippage/scans.tsv',usecols=0,dtype=np.int64)
def truth(time):
    bracket=np.searchsorted(stamps,time)
    clipped=np.clip(bracket,1,len(stamps)-1)
    legal=(bracket>0)&(bracket<len(stamps))&(stamps[clipped]-stamps[clipped-1]<=20_000_000)
    t=(time[legal]-offset)*1e-9
    rows=np.repeat(np.eye(4)[None,:,:],len(t),axis=0)
    rows[:,:3,:3]=orientations(t).as_matrix()
    rows[:,:3,3]=np.column_stack([np.interp(t,reference_time,col) for col in np.asarray(p).T])
    return legal,wm@rows@lb
good,gt=truth(expected)
times=expected[good]
if len(times)<2:raise RuntimeError('Insufficient independent reference')
ix=np.arange(len(times))
target=times.copy()+1_000_000_000
hi=np.minimum(np.searchsorted(times,target),len(times)-1)
lo=np.maximum(hi-1,0)
near=np.where(np.abs(times[hi]-target)<np.abs(times[lo]-target),hi,lo)
ok=(near>ix)&(np.abs(times[near]-target)<=60_000_000)
ii,jj=ix[ok],near[ok]
gt_motion=np.linalg.inv(gt[ii])@gt[jj]
r0=truth(np.array([json.loads((run/'slippage/sensor_receipt.json').read_text())['bootstrap_scan']]))[1]
anchor=np.loadtxt(run/'slippage/anchor.tsv')
anchor_m=np.eye(4)
anchor_m[:3,:3]=Rotation.from_quat(anchor[4:8]).as_matrix()
anchor_m[:3,3]=anchor[:3]

def rmse(x):
    return np.sqrt(np.mean(np.square(x)))
def stats(a):
    a=np.asarray(a)
    return dict(mean=a.mean(),median=np.median(a),p95=np.percentile(a,95),maximum=a.max())
def events(stamp,errors):
    result=[]
    start=previous=None
    for t,bad in zip(stamp,errors>.50):
        if not bad or (previous is not None and t-previous>200_000_000):
            if start is not None and previous-start>=1_000_000_000:result.append((start,previous))
            start=previous=None
        if bad:
            if start is None:start=t
            previous=t
    if start is not None and previous-start>=1_000_000_000:result.append((start,previous))
    return result

data={}
metrics=[]; timing=[]; curve=[]; full_trajectory=[]; loss_rows=[]
for arm in arms:
    folder=test/arm
    x=pd.read_csv(folder/'trajectory.csv',float_precision='round_trip')
    t=pd.read_csv(folder/'sampling_timing.csv')
    stage=pd.read_csv(folder/'t11_paths.csv')
    np.testing.assert_array_equal(x.stamp_ns,expected)
    np.testing.assert_array_equal(t.stamp_ns,expected)
    assert x.updates.between(0,1).all()
    pose=x[[f'state{i}{j}' for i in range(4) for j in range(4)]].to_numpy().reshape(-1,4,4)
    difference=pose[good,:3,3]-gt[:,:3,3]
    ape=np.linalg.norm(difference,axis=1)
    ours=np.linalg.inv(pose[good][ii])@pose[good][jj]
    motion_error=np.linalg.inv(gt_motion)@ours
    orientation=Rotation.from_matrix(motion_error[:,:3,:3]).magnitude()*180/np.pi
    loss=events(times,ape)
    for a,b in loss:loss_rows.append(dict(arm=arm,start_s=(a-expected[0])*1e-9,end_s=(b-expected[0])*1e-9))
    core=x.total_s*1000-stage.load_ms
    res=(test/f'{arm}.time.txt').read_text()
    rss=re.search(r'Maximum resident set size \(kbytes\): (\d+)',res)
    wall=re.search(r'Elapsed \(wall clock\) time \(h:mm:ss or m:ss\): (\S+)',res)
    assert rss and wall
    metrics.append(dict(sequence='IILABS-Slippage',protocol='independent_acquisition_shared_wrong_mode_diagnostic',formal_accuracy='BLOCKED_WRONG_INITIAL_MODE',arm=arm,
          scans=len(expected),outputs=len(x),reference_pairs=len(times),reference_fraction=len(times)/len(expected),
          ate_rmse_m=rmse(ape),p95_m=np.percentile(ape,95),max_m=ape.max(),rpe_1s_pairs=len(ii),
          rpe_1s_translation_rmse_m=rmse(np.linalg.norm(motion_error[:,:3,3],axis=1)),rpe_1s_rotation_rmse_deg=rmse(orientation),
          severe_loss_count=len(loss),severe_loss_s=sum(b-a for a,b in loss)*1e-9,median_points=t.actual_ndt_input.median(),
          total_points=t.actual_ndt_input.sum(),reduced_fraction=1-t.actual_ndt_input.sum()/t.available.sum(),
          optimizer_converged=int(t.converged.sum()),ndt_updates=int(x.updates.sum()),fallbacks=int(t.fallback.sum()),
          selection_median_ms=t.selection_ms.median(),extra_ndt_selection_query_median_ms=t.query_ms.median(),
          optimizer_median_ms=t.ndt_ms.median(),core_median_ms=core.median(),e2e_median_ms=x.total_s.median()*1000,peak_rss_kib=int(rss[1]),
          whole_process_wall=wall[1]))
    for name,arr in {'choose_including_queries':t.selection_ms,'extra_ndt_selection_queries':t.query_ms,'optimizer_internal_including_leaf_queries':t.ndt_ms,
        'tracker_correction_including_optimizer':t.correct_ms,'core_except_disk_stage':core,'recorded_frame_e2e_with_disk_read':x.total_s*1000,
        'voxel_preprocessing':stage.voxel_ms,'disk_pcd_read':stage.load_ms}.items():
        timing.append(dict(arm=arm,phase=name,unit='ms',samples=len(arr),**stats(arr)))
    curve.append(pd.DataFrame(dict(arm=arm,stamp_ns=times,seconds=(times-expected[0])*1e-9,ape_m=ape,
                                  x=pose[good,0,3],y=pose[good,1,3],z=pose[good,2,3],
                                  ref_x=gt[:,0,3],ref_y=gt[:,1,3],ref_z=gt[:,2,3])))
    full_trajectory.append(x[['stamp_ns']+[f'state{i}{j}' for i in range(4) for j in range(4)]].assign(arm=arm))
    data[arm] = t.actual_ndt_input.mean()
summary=pd.DataFrame(metrics)
a=summary.iloc[0]
b=summary[summary.arm=='M1'].iloc[0]
delta=['ate_rmse_m','rpe_1s_translation_rmse_m','rpe_1s_rotation_rmse_deg','core_median_ms']
for col in delta:summary[col+'_delta_vs_A_pct']=100*(summary[col]/a[col]-1)
summary.to_csv(out/'INDEPENDENT_LOCALIZATION_RESULTS.csv',index=False,float_format='%.10g')
summary['average_points']=summary.arm.map(data)
summary['count_ratio_to_M1']=summary.average_points/data['M1']
summary['budget_comparable']=summary.count_ratio_to_M1.between(.9,1.1)
fixed=pd.read_csv(test/'terminal_probe.csv')
fixed['arm']=fixed.method.map({'OFF':'A','VOXEL_ONCE':'D','M1':'M1','RMS':'E'}).where(fixed.method.ne('RANDOM'),'C'+fixed.seed.astype(str))
terminal=fixed.groupby('arm').dx_m.agg(['median','max']).rename(columns={'median':'fixed_terminal_translation_median_m','max':'fixed_terminal_translation_max_m'})
summary=summary.merge(terminal,on='arm',validate='one_to_one')
comparitors=summary[summary.budget_comparable & ~summary.arm.isin(['A','M1'])]
for name in ('core_median_ms','ate_rmse_m','rpe_1s_translation_rmse_m','fixed_terminal_translation_median_m'):
    reference=summary[summary.arm.eq('M1')][name].iloc[0]
    summary[name+'_delta_vs_M1_pct']=100*(summary[name]/reference-1)
summary.to_csv(out/'EQUAL_BUDGET_SAMPLING_RESULTS.csv',index=False,float_format='%.10g')
pd.DataFrame(timing).to_csv(out/'RUNTIME_RESULTS.csv',index=False,float_format='%.10g')
pd.DataFrame(loss_rows,columns=['arm','start_s','end_s']).to_csv(out/'INDEPENDENT_LOSS_INTERVALS.csv',index=False)
pd.concat(full_trajectory).to_csv(out/'INDEPENDENT_TRAJECTORIES.csv.gz',index=False,float_format='%.12g',compression={'method':'gzip','mtime':0})
pd.concat(curve).to_csv(out/'INDEPENDENT_MATCHED_TRAJECTORIES.csv.gz',index=False,float_format='%.10g',compression={'method':'gzip','mtime':0})
fixed.to_csv(out/'COMMON_STATE_TERMINAL_RESULTS.csv',index=False,float_format='%.10g')
fig,ax=plt.subplots(1,2,figsize=(10,4.7),layout='constrained')
for arm,m in summary.set_index('arm').iterrows():
    ax[0].scatter(m.core_median_ms,1000*m.ate_rmse_m,s=55)
    dx,dy={'C7':(-12,9),'C19':(5,-13),'C31':(5,7)}.get(arm,(5,6))
    ax[0].annotate(arm,(m.core_median_ms,1000*m.ate_rmse_m),xytext=(dx,dy),textcoords='offset points')
for part in curve:
    ax[1].plot(part.seconds,part.ape_m,label=part.arm.iloc[0],linewidth=.9)
ax[0].set(xlabel='Core median (ms)',ylabel='Position ATE RMSE (mm)')
fig.suptitle('IILABS Slippage · shared wrong initialization · diagnostic only')
ax[1].set(xlabel='Seconds into test',ylabel='Position error (m)')
ax[1].legend(ncol=2)
fig.savefig(out/'INDEPENDENT_ACCURACY_COST.png',dpi=145)
m1=summary[summary.arm.eq('M1')].iloc[0]
cmp=[]
for _,v in comparitors.iterrows():
    precision=min(m1.ate_rmse_m/v.ate_rmse_m,m1.fixed_terminal_translation_median_m/v.fixed_terminal_translation_median_m)
    acceleration=m1.core_median_ms/v.core_median_ms
    noninferiority=max(m1.ate_rmse_m/v.ate_rmse_m,m1.rpe_1s_translation_rmse_m/v.rpe_1s_translation_rmse_m,
                       m1.rpe_1s_rotation_rmse_deg/v.rpe_1s_rotation_rmse_deg)
    cmp.append(dict(arm=v.arm,precision_route=precision<=.8 and acceleration<=1.05,
        efficiency_route=acceleration<=.8 and noninferiority<=1.05))
pd.DataFrame(cmp).to_csv(out/'MATCHED_BUDGET_GATE_RESULTS.csv',index=False)
identity=dict(bootstrap_reference_covered=bool(len(r0)),position_m=float(np.linalg.norm(r0[0,:3,3]-anchor[:3])) if len(r0) else None,
          rotation_deg=float(np.degrees(Rotation.from_matrix(r0[0,:3,:3].T@anchor_m[:3,:3]).magnitude())) if len(r0) else None)
trials=pd.read_csv(run/'slippage/bootstrap_trials.csv').sort_values('native_score',ascending=False)
trials['native_rank']=np.arange(1,len(trials)+1)
if len(r0):
    trials['offline_initial_position_error_m']=np.linalg.norm(trials[['x','y','z']].to_numpy()-r0[0,:3,3],axis=1)
trials.to_csv(out/'OFFLINE_BOOTSTRAP_AUDIT.csv',index=False,float_format='%.10g')
state={'independent_acquisition':'PASS','causal_initialization_procedure':'PASS',
       'initialization_qualification':'FAIL_WRONG_INITIAL_MODE','formal_independent_accuracy':'BLOCKED_WRONG_INITIAL_MODE',
       'reference_pairs':len(times),'initialization_offline_check':identity,
       'M1_reduction_pass':bool(b.reduced_fraction>=.5),'M1_full_core_reduction_pass':bool(b.core_median_ms<=.7*a.core_median_ms),
       'M1_numeric_comparison_only_under_wrong_start':bool(max(b[k]/a[k] for k in delta[:3])<=1.05 and b.severe_loss_count<=a.severe_loss_count),
       'same_budget_gate_by_baseline':cmp,
       'matched_budget_method_advantage':bool(cmp and all(x['precision_route'] or x['efficiency_route'] for x in cmp)),
       'normal_unseen_validation':'BLOCKED_SLIPPAGE_IS_STRESS_ACQUISITION',
       'system_paper':'NO-GO','sampling_paper':'BLOCKED','sampling_paper_qualified_evidence':False}
(out/'results.json').write_text(json.dumps(state,indent=2,default=lambda a:a.item())+'\n')
print(summary.to_string(index=False))
print(json.dumps(state,indent=2,default=lambda a:a.item()))
