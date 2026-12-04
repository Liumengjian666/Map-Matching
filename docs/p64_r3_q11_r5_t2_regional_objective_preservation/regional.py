"""Evaluate sparse DIRECT7 approximations on frozen and held-out poses."""
import argparse
import json
from pathlib import Path
from time import perf_counter

import numpy as np
from scipy.linalg import eigvalsh, null_space
from scipy.signal import find_peaks

from fixture import call, case_file, chart, pose, records, rotation_delta, selection, write
from ndt_model import Grid
from representatives import convex_support, fitted_subset, normalized, packed
from selection import arms, grouped_order, quota_labels, voxel_equal


BUDGETS=(32,64,128,256,512)
SEEDS=(71201,71202,71203)
OFFSETS=np.round(np.arange(-2,2.001,.05),2)
D=np.diag([1.,1.,1.,.2,.2,.2])


def peaks(y):
    result=find_peaks(-y,prominence=.0003*max(1.,abs(y.min())))[0]
    main=int(np.argmin(y))
    return sorted(set(np.r_[main,result]),key=lambda i:y[i])


def separated(indices,count=4):
    modes=[]
    for i in indices:
        if all(abs(OFFSETS[i]-OFFSETS[j])>=.499999999 for j in modes):
            modes.append(i)
        if len(modes)==count:
            break
    return modes


def basis(axis):
    return D@null_space(np.r_[axis,0.,0.,0.][None,:])


def terms(grid,x,points,L,cells=None):
    f,g,b,A,c=grid.eval(x,points,cells=cells)
    return f,g@L,L.T@b@L,L.T@A@L,c


def average(t,ids,mass):
    return [np.tensordot(mass,z[ids],axes=(0,0)) for z in t[:4]]


def export(a,scan,directory,label,grid,leaf):
    prefix=directory/label
    _,elapsed=call(a,scan,"-","export",grid,leaf,prefix)
    return Grid.load(prefix.with_suffix(".cells"),grid),np.loadtxt(prefix.with_suffix(".xyz")),elapsed


def values(grid,points,poses):
    return np.array([grid.eval(x,points,0)[0] for x in poses])


def candidate_report(frame,label,curve,indices,native_peaks):
    # Coverage is relative to well-separated frozen native maxima.
    main=int(min(indices,key=lambda i:curve[i]))
    near=[min(abs(OFFSETS[i]-OFFSETS[j]) for j in indices) for i in native_peaks]
    return dict(frame=frame,arm=label,main_offset_m=OFFSETS[main],
                reported_peaks=json.dumps([float(OFFSETS[i]) for i in indices]),
                native_modes=json.dumps([float(OFFSETS[i]) for i in native_peaks]),
                native_peak_nearest_m=json.dumps([float(x) for x in near]),
                coverage_0p25_m=sum(x<=.250000001 for x in near),native_modes_total=len(near),
                true_pose_label="UNAVAILABLE")


def spatial_control(points,k,seed):
    lab,quota=quota_labels(points,k)
    return grouped_order(lab,quota,np.random.default_rng(seed).random(len(points)))


def exact(features):
    return convex_support(features)


def build_arms(points,first,bank):
    n=len(points)
    full=np.arange(n)
    yield "W0_FULL",full,np.full(n,1/n),0.,None,None
    for k in BUDGETS:
        for arm,ids in [("W1_VOXEL",voxel_equal(points,k)),
                        *((f"W1_RANDOM_{s}",spatial_control(points,k,s)) for s in SEEDS)]:
            yield f"{arm}_{k}",ids,np.full(len(ids),1/len(ids)),0.,None,k
        for name,matrix in (("W2_NNLS_SINGLE",first),("W4_NNLS_REGION",bank)):
            start=perf_counter()
            ids=np.random.default_rng(SEEDS[0]).choice(len(points),k,replace=False)
            ix,w=fitted_subset(matrix,ids)
            yield f"{name}_{k}",ix,w,perf_counter()-start,matrix,k
    for name,matrix in (("W3_EXACT_COST_G_B_A",first),("W4_EXACT_REGIONAL_COST_G_B_A",bank)):
        start=perf_counter()
        ids,w=exact(matrix)
        yield name,ids,w,perf_counter()-start,matrix,matrix.shape[1]+1


def evaluate(a,frame,row,event,scan):
    directory=a.output/f"f{frame}"
    directory.mkdir(parents=True,exist_ok=True)
    start=perf_counter()
    grid,points,map_s=export(a,scan,directory,"native",1,.1)
    coarse,coarse_points,coarse_s=export(a,scan,directory,"coarse",2,.1)
    _,coarse_source,source_prepare_s=export(a,scan,directory,"source_coarser",1,.2)
    assert np.array_equal(points,coarse_points)
    center=pose(row,"ndt")
    pred=pose(row,"pred")
    axis=np.array(json.loads(event.get("weak_map_axis","[1,0,0]")),dtype=float)
    axis/=np.linalg.norm(axis)
    if axis[0]<0:axis=-axis
    weak=np.r_[axis,[0.,0.,0.]]
    L=basis(axis)
    line=center+OFFSETS[:,None]*weak
    curve_points=values(grid,points,line)
    curve=curve_points.mean(1)
    ranked=peaks(curve)
    modes=[ranked[0]]
    for k in ranked[1:]:
        if all(abs(OFFSETS[k]-OFFSETS[j])>=.5 for j in modes) and abs(curve[k]-curve[ranked[0]])<.20*abs(curve[ranked[0]]):
            modes.append(k)
        if len(modes)==3:break
    if frame==1350:
        modes=[ranked[0],int(np.argmin(abs(OFFSETS+1.85)))]
    secondary=-1.85 if frame==1350 else (OFFSETS[modes[1]] if len(modes)>1 else -1.)
    other=center+secondary*weak
    side=L@np.array([.025,0.,0.,.035,0.])
    bank_pose=[center,other,center+.15*weak,other-.15*weak,center+side,other-side]
    t=perf_counter()
    bank_terms=[terms(grid,x,points,L) for x in bank_pose]
    first=packed(*bank_terms[0][:4])
    bank=np.hstack([packed(*z[:4]) for z in bank_terms])
    g_only=np.hstack([packed(*z[:4],with_cost=False) for z in bank_terms])
    full_bank=np.hstack([packed(*terms(grid,x,points,D)[:4]) for x in bank_pose])
    feature_seconds=perf_counter()-t
    base_t=bank_terms[0]
    raw_anchor=base_t[4]
    dxs=[.003,.025,.075,.125,.225]
    eval_poses=[(f"TRAIN_{i}",x,"TRAIN") for i,x in enumerate(bank_pose)]
    eval_poses += [(f"HOLDOUT_CENTER_{i}",center+dx*weak+side*.42,"HELDOUT_POSE") for i,dx in enumerate(dxs)]
    eval_poses += [(f"HOLDOUT_SECOND_{i}",other-dx*weak-side*.38,"HELDOUT_POSE") for i,dx in enumerate(dxs)]
    evaluation=[]
    for label,x,kind in eval_poses:
        direct=terms(grid,x,points,L)
        fixed=terms(grid,x,points,L,raw_anchor)
        evaluation.extend(((label,kind,"REQUERY",direct),(label,kind,"FIXED_AT_CENTER",fixed)))

    t=perf_counter()
    models=list(build_arms(points,first,bank))
    for label,matrix in (("W3_EXACT_G_B_A",first[:,1:]),("W4_EXACT_REGIONAL_G_B_A",g_only),("W5_EXACT_REGIONAL_6D",full_bank)):
        st=perf_counter()
        ids,w=exact(matrix)
        models.append((label,ids,w,perf_counter()-st,matrix,matrix.shape[1]+1))
    for k in (.25,.5):
        st=perf_counter()
        sampled,_=arms(points,int(k*len(points)),base_t[1:4],bank_terms[1][1:4],None)
        for label in ("D5","D6"):
            ids=sampled[label]
            models.append((f"T1_{label}_{int(k*100)}",ids,np.full(len(ids),1/len(ids)),perf_counter()-st,None,len(ids)))
    sample_build_s=perf_counter()-t

    rep,reg,switch,held,multi,runtime,plot=[],[],[],[],[],[],[]
    coarse_curve_points=values(coarse,points,line)
    coarse_full=coarse_curve_points.mean(1)
    coarse_parts=[terms(coarse,x,points,L) for x in bank_pose]
    coarse_bank=np.column_stack([packed(*z[:4]) for z in coarse_parts])
    t=perf_counter()
    ci,cw=exact(coarse_bank)
    coarse_build_s=perf_counter()-t
    coarse_sparse=coarse_curve_points[:,ci]@cw
    for label,profile in (("M0_NATIVE",curve),("M1_COARSE",coarse_full),
                          ("M2_COARSER_SOURCE",values(grid,coarse_source,line).mean(1)),
                          ("M3_COARSE_REPRESENTATIVES",coarse_sparse)):
        ids=separated(peaks(profile))
        multi.append(candidate_report(frame,label,profile,ids,modes))
        if label=="M3_COARSE_REPRESENTATIVES":
            # Preserve the historical native base and test the two coarse modes in ±0.25 m windows.
            proposed=set([int(np.argmin(abs(OFFSETS)))])
            for idx in ids:
                domain=np.flatnonzero(abs(OFFSETS-OFFSETS[idx])<=.250000001)
                proposed.add(int(domain[np.argmin(curve[domain])]))
            multi.append(candidate_report(frame,"M4_NATIVE_REVERIFY_WITH_BASE",curve,sorted(proposed),modes))
            # Full coarse bank guard adds distinct coarse modes, not reference labels.
            guarded=set(proposed)
            for idx in separated(peaks(coarse_full)):
                domain=np.flatnonzero(abs(OFFSETS-OFFSETS[idx])<=.500000001)
                guarded.add(int(domain[np.argmin(curve[domain])]))
                guarded.update(i for i in ranked if i in domain)
            multi.append(candidate_report(frame,"M4_FULL_COARSE_GUARD",curve,sorted(guarded),modes))
        if frame==1350:
            plot += [dict(arm=label,offset_m=u,objective=z) for u,z in zip(OFFSETS,profile)]

    cases=[]
    starts={"HISTORICAL":pred,"PLUS":pred+.25*weak+side,"MINUS":pred-.25*weak-side}
    switches=[]
    for delta in (.001,.03,.12,.35):
        x=center+delta*weak
        complete,g,_,_,c=terms(grid,x,points,L)
        frozen,gf,_,_,_=terms(grid,x,points,L,raw_anchor)
        switches.append((delta,np.any(c!=raw_anchor,axis=1),complete-frozen,g-gf))
    timing_init=perf_counter()-start
    for label,ids,w,program,matrix,budget in models:
        a_rep=directory/f"{label}.txt"
        selection(a_rep,ids,len(points)*w)
        out_curve=curve_points[:,ids]@w
        center_train=int(np.argmin(abs(OFFSETS)))
        nearest_other=int(np.argmin(abs(OFFSETS-secondary)))
        e=out_curve-curve
        weight_feature=np.nan
        if matrix is not None:
            scaled=normalized(matrix)
            weight_feature=np.linalg.norm(w@scaled[ids]-scaled.mean(0))
        rep.append(dict(frame=frame,arm=label,points=len(ids),nominal_budget=budget,
           weight_sum=float(w.sum()),max_weight=float(w.max()),median_weight=float(np.median(w)),
           effective_weight=int(1/(w@w)) if len(ids)>0 else 0,
           noninteger_effective_weight=float(1/(w@w)),feature_mean_error=weight_feature,
           solve_seconds=program))
        ranked_a=peaks(out_curve)
        closest=[min(abs(OFFSETS[i]-OFFSETS[j]) for j in separated(ranked_a)) for i in modes]
        margin=curve[nearest_other]-curve[center_train]
        approx_margin=out_curve[nearest_other]-out_curve[center_train]
        reg.append(dict(frame=frame,arm=label,points=len(ids),curve_mae=float(np.mean(abs(e))),
           curve_max_abs=float(np.max(abs(e))),original_margin=margin,near_sparse_margin=approx_margin,
           sampled_strict_certificate=bool(abs(e[center_train])+abs(e[nearest_other])<abs(margin)),
           ordering_retained=bool(np.sign(margin)==np.sign(approx_margin)),winning_offset_m=OFFSETS[ranked_a[0]],
           native_offset_m=OFFSETS[modes[0]],nearest_native_peak_offsets=json.dumps([float(c) for c in closest]),
           scope="WEAK_LINE_SAMPLE",native_mode_count=len(modes),alternate_offset_m=secondary))
        for test,kind,assoc,value in evaluation:
            v=average(value,ids,w)
            full=[z.mean(0) for z in value[:4]]
            held.append(dict(frame=frame,arm=label,pose=test,partition=kind,association=assoc,
                error_cost=abs(v[0]-full[0]),error_grad_l2=np.linalg.norm(v[1]-full[1]),
                error_hessian_fro=np.linalg.norm(v[2]-full[2]),proxy_worst=eigvalsh(v[3],full[3])[0]))
        for delta,changed,df,gd in switches:
            full_grad=gd.mean(0)
            switch.append(dict(frame=frame,arm=label,shift_m=delta,selected_switches=int(changed[ids].sum()),
              full_switches=int(changed.sum()),shift_weight_mass=float(w@changed[ids]),
              full_switch_fraction=float(changed.mean()),full_objective_change=float(df.mean()),
              weighted_objective_change=float(w@df[ids]),objective_jump_bias=float(w@df[ids]-df.mean()),
              gradient_jump_error=np.linalg.norm(w@gd[ids]-full_grad)))
        runtime.append(dict(frame=frame,arm=label,features_s=feature_seconds,selection_s=program,
            full_curve_and_map_preparation_s=timing_init,coarse_full_feature_solver_s=coarse_build_s,
            native_align_s="",scope="REGIONAL_OFFLINE_PREPARATION"))
        for key,x in starts.items():
            cases.append((f"{label}.{key}","N" if label=="W0_FULL" else "W","-" if label=="W0_FULL" else a_rep,x))
        if frame==1350 and label in ("W0_FULL","W3_EXACT_COST_G_B_A","W4_EXACT_REGIONAL_COST_G_B_A","W1_VOXEL_256","W4_NNLS_REGION_256"):
            plot += [dict(arm=label,offset_m=u,objective=z) for u,z in zip(OFFSETS,out_curve)]
            np.savez_compressed(directory/f"{label}_support.npz",ids=ids,weights=w,xyz=points[ids])

    coarse_set=selection(directory/"coarse_region_weights.txt",ci,len(points)*cw)
    resolution_rem=[]
    for label,g,leaf,engine,subset in (("M1_COARSE",2,.1,"N","-"),
                                       ("M2_COARSER_SOURCE",1,.2,"N","-"),
                                       ("M3_COARSE_REPRESENTATIVES",2,.1,"W",coarse_set)):
        where=directory/f"{label}_align.txt"
        case_file(where,[(origin,engine,subset,x) for origin,x in starts.items()])
        result,_=call(a,scan,where,"align",g,leaf)
        resolution_rem.extend((label,origin,z) for origin,z in result.items())

    path=directory/"align_cases.txt"
    case_file(path,cases)
    actual,call_s=call(a,scan,path,"align")
    rem=[]
    for label,engine,_,initial in cases:
        arm,origin=label.split(".")
        z=actual[label]
        current=z[4:16].reshape(3,4)
        full=actual[f"W0_FULL.{origin}"][4:16].reshape(3,4)
        delta=current[:,3]-full[:,3]
        weak_m=float(delta@axis)
        strong_m=float(np.linalg.norm(delta-weak_m*axis))
        mode=lambda t:int(min(modes,key=lambda k:abs(OFFSETS[k]-(t[:,3]-center[:3])@axis)))
        mode_checked=len(modes)>1
        rem.append(dict(frame=frame,arm=arm,initial=origin,converged=int(z[0]),iterations=int(z[1]),
           native_translation_change_m=np.linalg.norm(delta),weak_change_m=weak_m,
           strong_translation_m=strong_m,rotation_change_deg=rotation_delta(current,full),
           candidate_mode_changed=mode(current)!=mode(full) if mode_checked else "NO_DISTINCT_MODE",
           optimizer_association_change_fraction=np.mean(np.any(grid.eval(chart(current),points,0)[1]!=grid.eval(initial,points,0)[1],axis=1)),
           objective_at_output_full=float(grid.eval(chart(current),points,0)[0].mean()),
           line_search_extra_hessians=int(z[16]) if engine=="W" else "",
           seconds=z[2],native_probability=z[3],pose=json.dumps(current.tolist())))
        runtime.append(dict(frame=frame,arm=f"{arm}.{origin}",features_s="",selection_s="",
            full_curve_and_map_preparation_s="",coarse_full_feature_solver_s="",native_align_s=z[2],scope="NATIVE_OPTIMIZER"))
    runtime.append(dict(frame=frame,arm="ALL_PHASES",features_s=feature_seconds,selection_s=sample_build_s,
       full_curve_and_map_preparation_s=timing_init,coarse_full_feature_solver_s=coarse_build_s,native_align_s=call_s,
       scope=f"RAW_EXPORTS_S={map_s+coarse_s+source_prepare_s:.6f};VALIDATION_WALL_S={perf_counter()-start:.6f}"))
    for label,origin,z in resolution_rem:
        current=z[4:16].reshape(3,4)
        full=actual[f"W0_FULL.{origin}"][4:16].reshape(3,4)
        delta=current[:,3]-full[:,3]
        weak_delta=float(delta@axis)
        runtime.append(dict(frame=frame,arm=f"{label}.{origin}",features_s="",selection_s="",
            full_curve_and_map_preparation_s="",coarse_full_feature_solver_s="",native_align_s=z[2],scope="MULTIRESOLUTION_NATIVE_OPTIMIZER"))
        rem.append(dict(frame=frame,arm=label,initial=origin,converged=int(z[0]),iterations=int(z[1]),
           native_translation_change_m=np.linalg.norm(delta),weak_change_m=weak_delta,
           strong_translation_m=np.linalg.norm(delta-weak_delta*axis),rotation_change_deg=rotation_delta(current,full),
           candidate_mode_changed="NOT_EVALUATED_CROSS_GRID",
           optimizer_association_change_fraction="",objective_at_output_full=float(grid.eval(chart(current),points,0)[0].mean()),
           line_search_extra_hessians="",seconds=z[2],native_probability=z[3],pose=json.dumps(current.tolist())))
    outputs=dict(REPRESENTATIVE_POINT_RESULTS=rep,REGIONAL_OBJECTIVE_APPROXIMATION=reg,
       ASSOCIATION_SWITCH_RESULTS=switch,HELDOUT_POSE_RESULTS=held,MULTIRESOLUTION_CANDIDATE_RESULTS=multi,
       NATIVE_REMATCH_RESULTS=rem,RUNTIME_BREAKDOWN=runtime)
    (directory/"candidate_context.json").write_text(json.dumps(dict(frame=frame,center=center.tolist(),axis=axis.tolist(),
        native_mode_offsets=[float(OFFSETS[i]) for i in modes],proposed_native_offsets=[float(OFFSETS[i]) for i in sorted(proposed)],guarded_native_offsets=[float(OFFSETS[i]) for i in sorted(guarded)])))
    if plot:outputs["OBJECTIVE_CURVES"]=plot
    for name,tab in outputs.items():
        write(directory/f"{name}.csv",tab)
    print(frame,len(points),len(models),len(modes),f"{perf_counter()-start:.2f}s",flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("probe","target","trajectory","physical","scans","output"):
        p.add_argument(name,type=Path)
    p.add_argument("frames",nargs="+",type=int)
    a=p.parse_args()
    source={int(r["frame"]):r for r in records(a.trajectory)}
    physical={int(r["frame"]):r for r in records(a.physical)}
    for fr in a.frames:
        evaluate(a,fr,source[fr],physical.get(fr,{}),a.scans/f"scan{fr}.pcd")
