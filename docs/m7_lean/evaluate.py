#!/usr/bin/env python3
"""Publish M7 evidence using the frozen M4 evaluation and paired runtime inputs."""
import json
from pathlib import Path
import re
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

root=Path(sys.argv[1]).resolve()
run,out=root/'run',root/'docs/m7_lean'
archive=Path('/home/jian/m4_frontend_ws/run/normal')
h41=Path('/home/jian/m4_handoff_ws/run/full')
m3=Path('/home/jian/shield1_mechanism_ws/docs/shield1_mechanism')
path=root/'docs/m4_state_handoff'
reference=pd.read_csv(path/'FROZEN_REFERENCE_PAIRS.csv').set_index('stamp_ns',verify_integrity=True)
rotation_record=json.loads((m3/'FROZEN_REFERENCE_TRANSFORM.json').read_text())
rotation,shift=np.array(rotation_record['rotation']),np.array(rotation_record['translation'])
axis=pd.read_csv(m3/'FROZEN_MAP_RECEIPT.csv').iloc[0][['axis_x','axis_y','axis_z']].to_numpy(float)
axis=rotation@(axis/np.linalg.norm(axis))
start=1706671544699671788
pose=['x','y','z','qx','qy','qz','qw']
metrics=['core_ms','callback_wall_ms','convert_ms','predict_ms','deskew_ms','frontend_pack_ms','h_screen_ms',
         'm2_initial_ms','select_ms','match_ms','h_validate_ms','m2_terminal_ms','ukf_wrapper_ms','ros_publish_ms']
runtime,eq,normal,short,resources=[],[],[],[],[]
assets=Path('/home/jian/p64_r3_q11_r5_t11_ws/run/assets')

def load(file):
    return pd.read_csv(file,float_precision='round_trip')

def write(rows,name):
    pd.DataFrame(rows).to_csv(out/(name+'.csv'),index=False,float_format='%.10g')

def rms(values):
    return float(np.sqrt(np.mean(np.square(values))))

def measure(dataset,variant,x):
    for stratum,part in [('all',x),('map_update',x[x.corrections.eq(1)]),
                         ('no_map_update',x[x.corrections.eq(0)]),
                         ('ndt_accepted',x[x.h_result.eq('NDT')]),('f_accepted',x[x.h_result.eq('F')])]:
        for key in metrics:
            if key in part and len(part):
                value=part[key].dropna()
                if len(value):
                    runtime.append(dict(dataset=dataset,variant=variant,stratum=stratum,metric=key,n=len(value),
                      mean_ms=value.mean(),median_ms=value.median(),p95_ms=value.quantile(.95),max_ms=value.max()))

def compare(dataset,a,b):
    np.testing.assert_array_equal(a.stamp_ns,b.stamp_ns)
    assert a.corrections.between(0,1).all() and b.corrections.between(0,1).all()
    assert a.ordered_matches.ne(0).all() and b.ordered_matches.ne(0).all()
    fields=['h_attempt','h_result','h_reason','h_seed_hits','h_end_hits','selected','corrections',
            'ordered_matches','effective','selected_coarse','selected_fine','h_nis','m2','h_end_m2','iter']
    mismatches={k:int((a[k].ne(b[k]) & ~(a[k].isna() & b[k].isna())).sum()) for k in fields if k in a and k in b}
    delta=a[['x','y','z']].to_numpy()-b[['x','y','z']].to_numpy()
    key=(a[pose].to_numpy()!=b[pose].to_numpy()).any(axis=1)
    eq.append(dict(dataset=dataset,scans=len(a),pose_mismatches=int(key.sum()),
                   max_position_difference_m=np.linalg.norm(delta,axis=1).max(),
                   **{k+'_mismatches':v for k,v in mismatches.items()},
                   status='PASS' if not key.any() and not any(mismatches.values()) else 'FAIL'))

def axial(x):
    g=x.set_index('stamp_ns',verify_integrity=True).join(reference)
    ref=g[['ref_x','ref_y','ref_z']].to_numpy()
    d=g[['x','y','z']].to_numpy()@rotation.T+shift-ref
    return g.assign(relative_s=(g.index-start)*1e-9,axial_m=d@axis,position_m=np.linalg.norm(d,axis=1))

def loss(frame):
    runs=[]
    active=previous=None
    for t,bad in zip(frame.index,abs(frame.axial_m)>2):
        if not bad or (previous is not None and t-previous>650000000):
            if active is not None and previous-active>=2e9:runs.append((active,previous))
            active=previous=None
        if bad:
            if active is None:active=t
            previous=t
    if active is not None and previous-active>=2e9:runs.append((active,previous))
    return runs

def resource():
    for directory in ('j_early','fast_early','j_late','fast_late','j_normal','fast_normal','full','cold_j','cold_fast'):
        entry=run/directory/'resources.txt'
        if not entry.exists():continue
        s=entry.read_text()
        r=re.search(r'Maximum resident set size \(kbytes\): (\d+)',s)
        elapsed=re.search(r'm:ss or m:ss\): (\S+)',s)
        if r:
            resources.append(dict(process=directory,max_rss_kib=int(r[1]),wall=elapsed[1] if elapsed else ''))

for case,lo,hi in [('early',0,200),('late',2524,2624)]:
    frames=[]
    for version,folder in [('J','j'),('J_fast','fast')]:
        a=load(run/f'{folder}_{case}'/'J.csv')
        assert len(a)==hi-lo and a.frame.iloc[0]==lo
        frames.append(a)
        measure(case,version,a)
        g=axial(a).dropna(subset=['axial_m'])
        bad=loss(g)
        short.append(dict(window=case,variant=version,scans=len(a),pairs=len(g),axial_rmse_m=rms(g.axial_m),
          position_rmse_m=rms(g.position_m),losses=len(bad),loss_s=sum(y-x for x,y in bad)*1e-9,
          accepted=int(a.corrections.sum()),core_p95_ms=a.core_ms.quantile(.95)))
    compare(case,*frames)

all_normal={'J':[],'J_fast':[]}
for area in ('east','west','turn'):
    cols=['stamp_ns','offset_ns']+[f'p{k}' for k in range(16)]
    truth=pd.read_csv(assets/area/'reference.tsv',sep=r'\s+',header=None,names=cols)
    def scores(a):
        g=a.merge(truth,on='stamp_ns',validate='one_to_one')
        return np.linalg.norm(g[['x','y','z']].to_numpy()-g[['p3','p7','p11']].to_numpy(),axis=1)
    old=load(archive/(area+'.csv'))
    baselines={label:scores(old[old.arm.eq(label)]) for label in ('A','J')}
    frames=[]
    for version,folder in [('J','j'),('J_fast','fast')]:
        a=load(run/f'{folder}_normal'/(area+'.csv'))
        error=scores(a)
        frames.append(a)
        all_normal[version].append(a.assign(error=error,base_a=baselines['A'],base_j=baselines['J']))
        measure(area,version,a)
        normal.append(dict(area=area,variant=version,scans=len(a),ATE_RMSE_m=rms(error),ape_p95_m=np.quantile(error,.95),
              max_m=error.max(),delta_vs_A_pct=100*(rms(error)/rms(baselines['A'])-1),
              delta_vs_historical_J_pct=100*(rms(error)/rms(baselines['J'])-1),median_points=a.selected.median(),
              status='PASS' if rms(error)<=1.05*min(map(rms,baselines.values())) else 'FAIL'))
    np.testing.assert_array_equal(frames[0][pose].to_numpy(),old[old.arm.eq('J')][pose].to_numpy())
    compare(area,*frames)

normal_p95={}
for version,frames in all_normal.items():
    a=pd.concat(frames)
    measure('normal_combined',version,a)
    normal_p95[version]=a[a.h_result.eq('NDT')].core_ms.quantile(.95)
    normal.append(dict(area='combined',variant=version,scans=len(a),ATE_RMSE_m=rms(a.error),ape_p95_m=a.error.quantile(.95),
           max_m=a.error.max(),delta_vs_A_pct=100*(rms(a.error)/rms(a.base_a)-1),
           delta_vs_historical_J_pct=100*(rms(a.error)/rms(a.base_j)-1),median_points=a.selected.median(),
           status='PASS' if rms(a.error)<=1.05*min(rms(a.base_a),rms(a.base_j)) else 'FAIL'))
eq_pass=all(x['status']=='PASS' for x in eq)
runtime_gain=1-normal_p95['J_fast']/normal_p95['J']
selected='J_fast' if eq_pass and runtime_gain>=.10 else 'J'
summary={'task':'M7-R1-LEAN-FRONTEND-FINALIZATION-AND-RUNTIME',
         'parent':'86ca7ed157c69f6e5d448bb4d77cdf126d295b66','plan_parent':'c34fbd66fa6d5fb3288be777528b09adc9873c97',
         'equivalence':'PASS' if eq_pass else 'FAIL','normal_ndt_core_p95_ms':normal_p95,
         'normal_ndt_core_p95_improvement_fraction':runtime_gain,'runtime_target':'PASS' if runtime_gain>=.10 else 'FAIL',
         'selected':selected}
write(eq,'EQUIVALENCE_RESULTS')
write(normal,'NORMAL_SCENE_REGRESSION')
write(short,'SHORT_WINDOW_RESULTS')

full_file=run/'full/J.csv'
if (run/'full/receipt.csv').is_file():
    full=load(full_file)
    original={label:load(h41/f'{label}.csv') for label in 'ABF'}
    for x in original.values():np.testing.assert_array_equal(full.stamp_ns,x.stamp_ns)
    c=axial(full)
    g=c.dropna(subset=['axial_m'])
    assert len(full)==2874 and len(g)==676 and full.corrections.between(0,1).all()
    fail=loss(g)
    xyz=g[['ref_x','ref_y','ref_z']].to_numpy()
    distance=np.r_[0.,np.linalg.norm(np.diff(xyz,axis=0),axis=1).cumsum()]
    stop=np.searchsorted(distance,distance+10)
    i=np.flatnonzero(stop<len(g)); j=stop[i]
    ok=distance[j]-distance[i]<=10.5
    e=g.axial_m.to_numpy()
    measure('full_return',selected,full)
    row=dict(arm=selected,scans=len(c),shared_reference_pairs=len(g),ax_rmse_m=rms(e),
      ax_p95_m=np.quantile(abs(e),.95),ax_max_m=abs(e).max(),position_rmse_m=rms(g.position_m),
      position_p95_m=g.position_m.quantile(.95),position_max_m=g.position_m.max(),
      severe_loss_runs=len(fail),first_severe_loss_s=(fail[0][0]-start)*1e-9 if fail else np.nan,
      severity_total_observed_s=sum(b-a for a,b in fail)*1e-9,
      accepted_observation_fraction=full.corrections.mean(),no_reliable_map=int(full.h_result.eq('NO_RELIABLE_MAP').sum()),
      ndt_frames=int(full.h_attempt.eq('NDT').sum()),f_frames=int(full.h_attempt.eq('F').sum()),
      selected_points_median=full.selected.median(),rpe10_pair_count=int(ok.sum()),
      rpe10_ax_rmse_m=rms(e[j[ok]]-e[i[ok]]),output_fraction=len(c)/2875)
    all_results=pd.read_csv(path/'CONTINUOUS_LOCALIZATION_RESULTS.csv')
    f=all_results[all_results.arm=='F'].iloc[0]
    assert int(f.rpe10_pair_count)==row['rpe10_pair_count']
    row['axial_delta_vs_F_pct']=100*(row['ax_rmse_m']/f.ax_rmse_m-1)
    row['rpe10_delta_vs_F_pct']=100*(row['rpe10_ax_rmse_m']/f.rpe10_ax_rmse_m-1)
    row['numeric_noninferior']=row['axial_delta_vs_F_pct']<=5 and row['rpe10_delta_vs_F_pct']<=5
    row['new_loss_vs_F']=sum(not any(a<=s and t<=b for a,b in loss(axial(original['F']).dropna(subset=['axial_m']))) for s,t in fail)
    all_results=pd.concat([all_results,pd.DataFrame([row])],ignore_index=True)
    all_results.to_csv(out/'CONTINUOUS_LOCALIZATION_RESULTS.csv',index=False,float_format='%.10g')
    write([dict(start_s=(a-start)*1e-9,end_s=(b-start)*1e-9,duration_s=(b-a)*1e-9) for a,b in fail],'LOSS_INTERVALS')
    keys=pose+['relative_s','axial_m','position_m','corrections','h_attempt','h_result','h_reason','selected','effective','core_ms','callback_wall_ms']
    c[keys].to_csv(out/'SHIELD1_TRAJECTORY.csv.gz',float_format='%.12g',compression={'method':'gzip','mtime':0})
    fig,axes=plt.subplots(2,1,figsize=(10,6),layout='constrained')
    for label,x in list(original.items())+[(selected,full)]:
        z=axial(x).dropna(subset=['axial_m'])
        for p,key in zip(axes,['axial_m','position_m']):
            p.plot(z.relative_s,abs(z[key]),label=label)
    for p,y in zip(axes,['Absolute axial error (m)','Position error (m)']):
        p.set_yscale('symlog',linthresh=2);p.set_ylabel(y);p.legend()
    axes[-1].set_xlabel('Seconds from frozen return start')
    fig.savefig(out/'SHIELD1_ERRORS.png',dpi=140)
    summary['full']=row
    summary['localization']='PASS' if row['numeric_noninferior'] and row['new_loss_vs_F']==0 and row['position_max_m']<=1.05*f.position_max_m else 'FAIL'
resource()
write(resources,'PROCESS_RESOURCES')
write(runtime,'RUNTIME_BREAKDOWN')
(out/'results.json').write_text(json.dumps(summary,indent=2,allow_nan=False,default=lambda a:a.item())+'\n')
print(json.dumps(summary,indent=2,allow_nan=False,default=lambda a:a.item()))
