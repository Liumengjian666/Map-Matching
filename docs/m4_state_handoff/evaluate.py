#!/usr/bin/env python3
"""Join only frozen strict reference pairs and measure initialization qualification."""
import argparse
import json
from pathlib import Path
import numpy as np
import pandas as pd

FORK = 1706671544699671788
SHORT_S = 20
MAX_GAP_S = .65
MIN_PAIRS = 30
MIN_MAP_VALID_FRACTION = .95

def evaluate(previous, ref, map_receipt, transform, run, out, raw_ref=None):
    pairs = pd.read_csv(ref)
    pairs['elapsed_s'] = (pairs.stamp_ns-FORK)*1e-9
    pairs = pairs[pairs.elapsed_s.between(0, SHORT_S, inclusive='left')]
    model = json.loads(transform.read_text())
    R, d = np.array(model['rotation']), np.array(model['translation'])
    receipt = pd.read_csv(map_receipt).iloc[0]
    axis = receipt[['axis_x','axis_y','axis_z']].to_numpy(float)
    axis /= np.linalg.norm(axis)
    columns = ['x','y','z']
    init_w0 = np.array(json.loads((previous/'INITIALIZATION_DIAGNOSTIC.json').read_text())['M4_shared_warm_xyz'])
    author = pd.read_csv(run/'W1.csv')
    snapshots = [line.split() for line in (run/'handoff.txt').read_text().strip().splitlines()]
    fields = snapshots[-1]
    assert int(fields[0])==int(fields[1])==int(fields[22]) and int(fields[0])<FORK
    values=np.array(fields[2:],float)
    G=values[16:19]
    author_p=values[0:3]
    history = pd.read_csv(run/'author_motion.csv', sep=r'\s+', header=None)
    assert len(history)>2 and history[0].is_monotonic_increasing and int(history[0].iloc[-1])==int(fields[0])
    # Use integer-safe extraction, in particular when a nanosecond timestamp is adjacent to floats.
    states = {
        'schema_version': 1, 'fork_scan_ns': FORK, 'state_ns': int(fields[0]),
        'latest_map_observation_ns': int(fields[1]), 'synchronized_last_imu_ns': int(fields[22]),
        'p_W_m': author_p.tolist(), 'q_W_I_xyzw': values[3:7].tolist(),
        'v_W_m_per_s': values[7:10].tolist(), 'acc_bias_I_m_per_s2': values[10:13].tolist(),
        'gyro_bias_I_rad_per_s': values[13:16].tolist(), 'gravity_compensation_W_m_per_s2': G.tolist(),
        'physical_gravity_W_m_per_s2': (-G).tolist(), 'accelerometer_scale': values[19],
        'synchronized_imu_acc_raw': list(map(float,fields[23:26])),
        'synchronized_imu_gyro_rad_s': list(map(float,fields[26:29])),
        'last_observation_effective_count': int(fields[29]),
        'history_samples': len(history), 'history_start_ns': int(history[0].iloc[0]),
        'initial_P_source': 'native UKF constructor, 0.01 I_16',
        'native_UKF_initial_covariance_diagonal': [.01]*16,
    }
    (out/'INITIAL_STATE_SNAPSHOT.json').write_text(json.dumps(states,indent=2)+'\n')

    raxis=R@axis
    def join(frame):
        frame=frame.merge(pairs,on='stamp_ns',how='left',validate='one_to_one')
        for key in ('', 'pred_', 'match_'):
            if all(key+c in frame for c in columns):
                diff=frame[[key+c for c in columns]].to_numpy()@R.T+d-frame[['ref_x','ref_y','ref_z']].to_numpy()
                frame[key+'ax_m']=diff@raxis
                frame[key+'err_m']=np.linalg.norm(diff,axis=1)
        frame['time_from_fork_s']=(frame.stamp_ns-FORK)*1e-9
        return frame

    cases = [('W0',pd.read_csv(previous/'FRAME_TRACE_F.csv.gz'),init_w0),
             ('W1',author,author_p)]
    if (run/'W2/F.csv').is_file():
        cases.append(('W2',pd.read_csv(run/'W2/F.csv'),author_p))
    trace, summary, propagation, runtime = [], [], [], []
    for arm,frame,initial in cases:
        frame=frame[(frame.stamp_ns>=FORK)&(frame.stamp_ns<FORK+SHORT_S*10**9)]
        if frame.empty:
            raise ValueError(f'{arm} emitted no short-window scans')
        frame=join(frame).assign(arm=arm)
        found=frame[frame.ax_m.notna()]
        if found.empty or found.stamp_ns.iloc[0]!=FORK:
            raise ValueError(f'{arm} missing legal frozen fork reference')
        first_ref=found[['ref_x','ref_y','ref_z']].iloc[0].to_numpy()
        initial_ax=float((R@initial+d-first_ref)@raxis)
        supported=(frame.effective>0)&(frame.get('corrections',1)>0)
        error=found.ax_m.abs()
        elapsed=found.elapsed_s.to_numpy()
        # Do not infer continuous behavior through uncovered gaps.
        worst=0.
        beg=last=None
        for t, failure in zip(elapsed,error>2):
            if not failure:
                beg=last=None
                continue
            if last is None or t-last>MAX_GAP_S:
                beg=t
            worst=max(worst,t-beg)
            last=t
        gap=float(np.diff(np.r_[0,elapsed,SHORT_S]).max())
        first_pred=frame.get('pred_ax_m',pd.Series([np.nan])).iloc[0]
        initial_pass=abs(initial_ax)<=1 and (not np.isfinite(first_pred) or abs(first_pred)<=1)
        qualified=(initial_pass and worst<2 and len(found)>=MIN_PAIRS
                   and supported.mean()>=MIN_MAP_VALID_FRACTION and len(frame)>=190)
        summary.append(dict(arm=arm,short_scans=len(frame),strict_60ms_pairs=len(found),
            useful_observations=int(supported.sum()),valid_observation_fraction=supported.mean(),
            initial_axial_to_first_ref_m=initial_ax,first_pred_axial_m=first_pred,
            first_output_axial_m=found.ax_m.iloc[0],axial_rmse_m=np.sqrt(np.mean(error**2)),
            axial_p95_m=np.percentile(error,95),axial_max_m=error.max(),
            longest_supported_run_over_2m_s=worst,maximum_ref_gap_s=gap,
            first_ref_over_2m_s=float(found.loc[error>2,'elapsed_s'].min()),
            status='PASS' if qualified else 'FAIL'))
        trace.append(frame.assign(phase='return'))
        keep=['stamp_ns','time_from_fork_s','pred_ax_m','match_ax_m','ax_m','pred_err_m','match_err_m','err_m',
              'pred_x','pred_y','pred_z','pred_vx','pred_vy','pred_vz','vx','vy','vz','bax','bay','baz','bgx','bgy','bgz','effective']
        propagation.append(frame.reindex(columns=['arm']+keep))
        for path,subset in [('support',frame[supported]),('no_support_or_update',frame[~supported])]:
            if len(subset):
                times=subset.core_ms
                runtime.append(dict(arm=arm,path=path,scans=len(times),mean_ms=times.mean(),
                    median_ms=times.median(),p95_ms=times.quantile(.95),max_ms=times.max()))
    def write(rows,filename):
        (rows if isinstance(rows,pd.DataFrame) else pd.DataFrame(rows)).to_csv(out/filename,index=False,float_format='%.10g')
    turn_start=1706671529200000000
    warm=pd.read_csv(Path('/home/jian/m4_shield1_ws/run/continuous/warm.csv'))
    turn_parts=[('W0',warm[warm.stamp_ns>=turn_start]),('W1',author[author.stamp_ns<FORK])]
    turn_trace=[]
    for arm, frame in turn_parts:
        if raw_ref is not None:
            raw=np.loadtxt(raw_ref)
            raw=raw[(raw[:,0]>=turn_start*1e-9)&(raw[:,0]<FORK*1e-9)]
            stamps=frame.stamp_ns.to_numpy(np.int64)
            scan_times=stamps*1e-9
            found={}
            for time,*point in raw[:,:4]:
                index=np.abs(scan_times-time).argmin()
                err=abs(scan_times[index]-time)
                if err<=.06 and (index not in found or found[index][0]>err):
                    found[index]=(err,time,*point)
            pairs=pd.DataFrame([(stamps[i],time,*point) for i,(_,time,*point) in found.items()],
                columns=['stamp_ns','ref_ts','ref_x','ref_y','ref_z']).assign(
                    elapsed_s=lambda value:(value.stamp_ns-FORK)*1e-9)
        turn_trace.append(join(frame).assign(arm=arm,phase='turn'))
    trace=turn_trace+trace
    write(pd.concat(trace,ignore_index=True),'INITIALIZATION_CAUSAL_TRACE.csv')
    write(pd.concat(propagation,ignore_index=True),'IMU_PROPAGATION_COMPARISON.csv')
    write(summary,'SHORT_WINDOW_QUALIFICATION.csv')
    write(runtime,'RUNTIME_RESULTS.csv')
    print(pd.DataFrame(summary).to_string(index=False))

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    for arg in ('previous','ref','map_receipt','transform','run','out'):
        parser.add_argument(arg,type=Path)
    parser.add_argument('--raw-ref',type=Path)
    evaluate(**vars(parser.parse_args()))
