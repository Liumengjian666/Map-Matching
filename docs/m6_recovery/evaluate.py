#!/usr/bin/env python3
"""Evaluate the preregistered windows with the inherited reference transform."""
import json
from pathlib import Path
import sys
import numpy as np
import pandas as pd

root=Path(sys.argv[1]).resolve()
run,out=root/'run',root/'docs/m6_recovery'
archive=Path('/home/jian/m4_frontend_ws/run')
shield=Path('/home/jian/shield1_mechanism_ws/docs/shield1_mechanism')
reference=pd.read_csv(root/'docs/m4_state_handoff/FROZEN_REFERENCE_PAIRS.csv')
contract=json.loads((shield/'FROZEN_REFERENCE_TRANSFORM.json').read_text())
rotation,shift=np.array(contract['rotation']),np.array(contract['translation'])
axis=pd.read_csv(shield/'FROZEN_MAP_RECEIPT.csv').iloc[0][['axis_x','axis_y','axis_z']].to_numpy(float)
axis=rotation@(axis/np.linalg.norm(axis))
start=1706671544699671788
fields=['x','y','z','qx','qy','qz','qw']
diagnostic=[2524,2531,2540,2548,2557,2568,2593,2611]
runtime, windows, normal, entries, coverage, emissions = [],[],[],[],[],[]

def rms(x):
    return float(np.sqrt(np.mean(np.square(x))))

def relative10(x):
    distances=np.r_[0.,np.linalg.norm(np.diff(x[['ref_x','ref_y','ref_z']],axis=0),axis=1).cumsum()]
    ends=np.searchsorted(distances,distances+10.)
    lo=np.flatnonzero(ends<len(x))
    hi=ends[lo]
    ok=distances[hi]-distances[lo]<=10.5
    return rms(x.axial.to_numpy()[hi[ok]]-x.axial.to_numpy()[lo[ok]]) if ok.any() else np.nan

def severe(frame):
    intervals=[]
    first=last=None
    for row in frame.itertuples():
        bad=abs(row.axial)>2
        if not bad or (last is not None and row.time-last>.65):
            if first is not None and last-first>=2:
                intervals.append((first,last))
            first=last=None
        if bad:
            if first is None:
                first=row.time
            last=row.time
    if first is not None and last-first>=2:
        intervals.append((first,last))
    return intervals

def time(case,arm,kind,data,columns):
    for key in columns:
        if key not in data:continue
        y=data[key].dropna()
        if len(y):
            runtime.append(dict(window=case,arm=arm,kind=kind,metric=key,n=len(y),mean=y.mean(),
                median=y.median(),p95=y.quantile(.95),maximum=y.max()))

def analyze_engine(case,arm,ev):
    entries.append(ev.assign(window=case,arm=arm))
    time(case,arm,'trigger_check',ev,['total_ms'])
    time(case,arm,'actual_bank',ev[ev.slots>0],['single_ms','past_ms','refine_ms','guard_ms','total_ms','slots','modes'])

frozen=pd.read_csv('/home/jian/m4_handoff_ws/run/full/F.csv')
for case, low, high in [('early',0,200),('late',2524,2624),('fixed',2524,2624)]:
    directory=run/case
    file=directory/'R.csv'
    if not file.exists() or not (directory/'receipt.csv').exists():continue
    h=pd.read_csv(archive/('late' if case=='fixed' else case)/'H.csv')
    fs=frozen[(frozen.frame>=low)&(frozen.frame<high)]
    ev=pd.read_csv(directory/'recovery_events.csv')
    if case=='fixed':
        assert set(ev.frame).issubset(diagnostic)
        assert not ev.outcome.eq('RECOVERY_ADMITTED').any()
    local_control=directory/'F.csv'
    if local_control.exists():
        recheck=pd.read_csv(local_control)
        np.testing.assert_array_equal(recheck.loc[recheck.frame.between(low,high-1),fields],fs[fields])
    analyze_engine(case,'R',ev)
    for arm,src in [('F',fs),('H',h),('R',pd.read_csv(file))]:
        a=src[(src.frame>=low)&(src.frame<high)].copy()
        np.testing.assert_array_equal(a.stamp_ns,fs.stamp_ns)
        assert a.corrections.between(0,1).all()
        a=a.merge(reference,on='stamp_ns',how='left',validate='one_to_one')
        a['time']=(a.stamp_ns-start)*1e-9
        delta=a[['x','y','z']].to_numpy()@rotation.T+shift-a[['ref_x','ref_y','ref_z']].to_numpy()
        a['axial']=delta@axis
        a['position']=np.linalg.norm(delta,axis=1)
        emissions.append(a.assign(window=case,arm=arm))
        b=a[a.axial.notna()]
        loss=severe(b)
        windows.append(dict(window=case,arm=arm,scans=len(a),pairs=len(b),axial_rmse_m=rms(b.axial),
          axial_p95_m=abs(b.axial).quantile(.95),position_rmse_m=rms(b.position),position_max_m=b.position.max(),
          relative10_m=relative10(b),losses=len(loss),first_loss_s=loss[0][0] if loss else np.nan,
          loss_s=sum(end-begin for begin,end in loss),updates=int(a.corrections.sum()),
          support_drops=int(a.h_reason.eq('F_INSUFFICIENT_SUPPORT').sum()) if arm in ('H','R') else np.nan,
          attempts=len(ev) if arm=='R' else 0,banks=int((ev.slots>0).sum()) if arm=='R' else 0,
          committed=int((ev.outcome=='RECOVERY_ADMITTED').sum()) if arm=='R' else 0,
          core_median_ms=a.core_ms.median(),core_p95_ms=a.core_ms.quantile(.95)))
        time(case,arm,'all_scans',a,['core_ms','select_ms','match_ms'])
        time(case,arm,'no_bank',a[~a.stamp_ns.isin(ev.stamp_ns)] if arm=='R' else a,['core_ms'])
    cand=pd.read_csv(directory/'recovery_candidates.csv')
    cand=cand.merge(reference,on='stamp_ns',how='left',validate='many_to_one')
    errors=cand[['x','y','z']].to_numpy()@rotation.T+shift-cand[['ref_x','ref_y','ref_z']].to_numpy()
    cand['ref_axial_abs_m']=np.abs(errors@axis)
    cand['ref_position_m']=np.linalg.norm(errors,axis=1)
    cand['near_conditional_axial']=cand.ref_axial_abs_m.le(.5)
    cand.to_csv(out/('BANK_'+case.upper()+'.csv'),index=False,float_format='%.12g')
    for frame in (diagnostic if case=='fixed' else ev.frame):
        c=cand[cand.frame==frame]
        e=ev[ev.frame==frame]
        def group(stage,legal=None):
            part=c[c.stage.isin(stage)]
            return part if legal is None else part[part[legal].astype(bool)]
        raw=group(['SLOT'])
        scored=group(['SLOT'],'single_legal')
        if len(raw):
            assert len(raw)==23 and np.array_equal(np.sort(raw.slot),np.arange(-11,12))
        refined=group(['REFINED','BASE'],'single_legal')
        one,three=group(['TOP_SINGLE']),group(['TOP_TEMPORAL'])
        def closest(rows):
            return rows.ref_axial_abs_m.min() if len(rows) else np.nan
        def rank(rows,key):
            if rows.ref_axial_abs_m.isna().all(): return np.nan
            winners=np.flatnonzero(rows.sort_values(key,kind='stable').near_conditional_axial)
            return int(winners[0])+1 if len(winners) else np.nan
        coverage.append(dict(window=case,frame=frame,strict_reference=bool((fs.frame.eq(frame)&fs.stamp_ns.isin(reference.stamp_ns)).any()),
            outcome=e.outcome.iloc[0] if len(e) else 'NOT_F',slots=len(raw),supported_slots=len(scored),
            possible_near_slots=int(raw.near_conditional_axial.sum()),supported_near_slots=int(scored.near_conditional_axial.sum()),
            closest_slot_m=closest(raw),closest_supported_slot_m=closest(scored),closest_refined_m=closest(refined),
            single_rank_near=rank(refined,'single_loss'),temporal_rank_near=rank(refined[refined.temporal_legal.astype(bool)],'temporal_loss'),
            top_single_axial_m=closest(one),top_temporal_axial_m=closest(three),
            optimized_trials=int(c.stage.eq('REFINED').sum()),refined_modes=int(e.modes.iloc[0]) if len(e) else 0))
    banks=ev.loc[(ev.slots>0)&ev.trigger.ne('FIXED_SHADOW'),'stamp_ns']
    assert (banks.diff().dropna()>=10**9).all()

fx=Path('/home/jian/p64_r3_q11_r5_t11_ws/run/assets')
tables=[]
for area in ('east','west','turn'):
    file=run/'normal'/f'{area}.csv'
    if not file.exists():continue
    a=pd.concat([pd.read_csv(archive/'normal'/f'{area}.csv'),pd.read_csv(file)])
    cols=['stamp_ns','offset_ns']+[f'p{k}' for k in range(16)]
    truth=pd.read_csv(fx/area/'reference.tsv',sep=r'\s+',header=None,names=cols)
    a=a.merge(truth,on='stamp_ns',validate='many_to_one')
    a['error']=np.linalg.norm(a[['x','y','z']].to_numpy()-a[['p3','p7','p11']].to_numpy(),axis=1)
    a['area']=area
    tables.append(a)
    for arm in 'RS':
        ev=pd.read_csv(str(file)+f'.{arm}_events')
        analyze_engine(area,arm,ev)
if tables:
    all_frames=pd.concat(tables)
    for name,tab in [*all_frames.groupby('area'),('combined',all_frames)]:
        for arm,data in tab.groupby('arm'):
            baseline={'R':'H','S':'J'}.get(arm,'A')
            a,b=(tab[tab.arm==x] for x in ('A',baseline))
            np.testing.assert_array_equal(a.stamp_ns,data.stamp_ns)
            assert data.corrections.between(0,1).all()
            error=rms(data.error)
            normal.append(dict(area=name,arm=arm,frames=len(data),ate_rmse_m=error,
              increment_vs_a_pct=100*(error/rms(a.error)-1),increment_vs_config_pct=100*(error/rms(b.error)-1),
              identical=int((data[fields].to_numpy()==b[fields].to_numpy()).all(axis=1).sum()),
              median_points=data.selected.median(),core_median_ms=data.core_ms.median(),core_p95_ms=data.core_ms.quantile(.95),
              status='PASS' if error<=1.05*min(rms(a.error),rms(b.error)) else 'FAIL'))
            time(name,arm,'all_scans',data,['core_ms','select_ms','match_ms'])

for name,value in [('CANDIDATE_RESULTS',coverage),('RECOVERY_EVENTS',entries),('SHORT_WINDOW_RESULTS',windows),
                   ('NORMAL_SCENE_REGRESSION',normal),('RUNTIME_RESULTS',runtime)]:
    data=pd.concat(value) if name=='RECOVERY_EVENTS' and value else pd.DataFrame(value)
    data.to_csv(out/(name+'.csv'),index=False,float_format='%.10g')
if emissions:
    pd.concat(emissions).to_csv(out/'SHIELD1_WINDOW_TRACE.csv.gz',index=False,compression={'method':'gzip','mtime':0})
print(pd.DataFrame(windows).to_string(index=False))
print(pd.DataFrame(coverage).to_string(index=False))
print(pd.DataFrame(normal).to_string(index=False))
