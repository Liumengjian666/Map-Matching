"""Reference-blind, per-return IILABS resolution experiment."""
from pathlib import Path
from time import perf_counter
import sys

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0,str(Path(__file__).resolve().parent.parent/"p64_r3_q11_r5_t6_incremental_geometric_information"))
from beam_surface import Surface, VALID, voxel_ids
from audit import group_ids, select_adaptive, uniform_voxel_budget
from solvers import exact_line, weights

ABS_CLIP=.10
NAMES=("A0_COARSE","A1_FINE","A2_CASCADE","A3_INCREMENT","A4_ABSOLUTE","A5_ADAPTIVE","A6_VOXEL")


def pose_matrix(row):
    return np.array([[float(row[f"ndt{i}{j}"]) for j in range(4)] for i in range(4)])


def query(surface, endpoints, axis):
    dist,key=surface.tree.query(endpoints,distance_upper_bound=.18)
    ix=np.flatnonzero(np.isfinite(dist))
    keys=key[ix]
    surface.fit(keys)
    out=np.full((len(endpoints),12),np.nan)
    for i,k in zip(ix,keys):
        if surface.valid[k]!=VALID:
            continue
        p,B,lo,hi,rough,count=surface.fits[k]
        diff=endpoints[i]-p
        normal=B[:,0]
        signed=diff@normal
        xy=diff@B[:,1:]
        if np.any(xy<lo+.008) or np.any(xy>hi-.008) or abs(signed)>.12:
            continue
        out[i]=np.r_[signed,normal@axis,rough,normal,p,k,count,np.linalg.norm(diff-signed*normal)]
    return out


def valid(row):
    return np.isfinite(row[:,0])


def robust_cost(r,w):
    return float(w@np.minimum(r*r,ABS_CLIP**2)/w.sum())


def profile_information(mid,minus,plus):
    samples=(minus,mid,plus)
    consistent=np.logical_and.reduce([valid(q) for q in samples])
    signs=[]
    for q in samples:
        cosine=np.einsum("ij,ij->i",q[:,3:6],mid[:,3:6])
        consistent &= abs(cosine)>=.90
        signs.append(np.sign(cosine))
    r=np.stack([q[:,0]*sign for q,sign in zip(samples,signs)])
    sigma=.015+np.nan_to_num(mid[:,2],nan=.025)
    beta=.008+np.nan_to_num(mid[:,2],nan=.025)
    d=abs(np.array([r[0]-r[1],r[1]-r[2],r[0]-r[2]]))
    information=np.nan_to_num(d*d/(2*sigma**2))
    margin=np.nan_to_num(np.maximum(0,d*d-2*beta*d)/(2*sigma**2))
    return np.where(consistent,information.mean(axis=0),0.),np.where(consistent,margin.min(axis=0),0.)


def choose(method,points,full_ids,coarse,fine,ic,ifine,mc,mf,budget):
    cv,fv=valid(coarse),valid(fine)
    common=np.flatnonzero(cv&fv)
    if method==NAMES[0]:
        return full_ids,np.zeros(len(full_ids),bool)
    if method in NAMES[1:3]:
        return full_ids,np.ones(len(full_ids),bool)
    if method in NAMES[3:5]:
        score=np.maximum(0,ifine-ic) if method==NAMES[3] else ifine
        groups=group_ids(fine[common,6:9],fine[common,3:6])
        ids=common[select_adaptive(groups,score[common],budget)]
        return ids,np.ones(len(ids),bool)
    if method==NAMES[6]:
        ids=common[uniform_voxel_budget(points[common],budget)]
        return ids,np.ones(len(ids),bool)
    # Preserve reliable coarse representations. Comparisons are reference-free.
    use_fine=fv&(~cv|(mf>1.10*mc))
    pool=np.flatnonzero(cv|fv)
    selected_map=np.where(use_fine[:,None],fine,coarse)
    qualification=np.where(use_fine,mf,mc)
    weak=np.where(use_fine,np.abs(fine[:,1]),np.abs(coarse[:,1]))
    # When both robust margins are zero, use local sensitivity only to break ties.
    quality=qualification+1.e-6*np.nan_to_num(weak)**2
    groups=group_ids(selected_map[pool,6:9],selected_map[pool,3:6])
    ids=pool[select_adaptive(groups,quality[pool],budget)]
    return ids,use_fine[ids]


def mix_query(maps,position,axis,use_fine):
    result=np.full((len(position),12),np.nan)
    for i in (0,1):
        ix=use_fine==bool(i)
        if ix.any():
            result[ix]=query(maps[i],position[ix],axis)
    return result


def solve(maps,xyz,points,axis,ids,use_fine,origin,bound,cascade=False):
    init=origin[ids]
    w=weights(points[ids])
    if cascade:
        coarse=query(maps[0],xyz[ids],axis)
        ok=valid(coarse)
        seed=exact_line(coarse[ok,0],coarse[ok,1],w[ok],bound) if ok.any() else 0.
        current=mix_query(maps,xyz[ids]+seed*axis,axis,use_fine)
        keep=valid(current)
        d=exact_line(current[keep,0]-seed*current[keep,1],current[keep,1],w[keep],bound) if keep.any() else 0.
        first=seed
    else:
        d=exact_line(init[:,0],init[:,1],w,bound)
        first=d
        current=mix_query(maps,xyz[ids]+d*axis,axis,use_fine)
        keep=valid(current)
        if keep.sum()>=30 and w[keep].sum()>=.65:
            d=exact_line(current[keep,0]-d*current[keep,1],current[keep,1],w[keep],bound)
    end=mix_query(maps,xyz[ids]+d*axis,axis,use_fine)
    keep=valid(end)
    support=w[keep].sum()
    before=robust_cost(init[keep,0],w[keep]) if support else np.nan
    after=robust_cost(end[keep,0],w[keep]) if support else np.nan
    accepted=bool(keep.sum()>=30 and support>=.65 and after<=before+1.e-12)
    changed=float(np.mean(end[keep,9]!=init[keep,9])) if keep.any() else np.nan
    curvature=float(w@((abs(init[:,0])<ABS_CLIP)*init[:,1]**2))
    return dict(attempted=d,first=first,step=d if accepted else 0.,accepted=accepted,common_support=float(support),
                before=before,after=after,final_cost=after if accepted else robust_cost(init[:,0],w),
                gradient=float(w@np.where(abs(init[:,0])<ABS_CLIP,2*init[:,0]*init[:,1],0.)),
                initial_H=curvature,changed_surfaces=changed,boundary=bool(abs(d)>=bound-1.e-7))


def repair_step(maps,xyz,points,axis,ids,expr,origin,fit):
    if not (fit["boundary"] or fit["changed_surfaces"]>.50 or not fit["accepted"]):
        return fit["step"],False,fit["common_support"],fit["before"],fit["after"]
    endpoint=fit["attempted"]
    offsets=(0.,endpoint*.5,endpoint)
    trials=[origin[ids]]+[mix_query(maps,xyz[ids]+u*axis,axis,expr) for u in offsets[1:]]
    common=np.logical_and.reduce([valid(x) for x in trials])
    w=weights(points[ids])
    coverage=float(w[common].sum())
    if common.sum()<30 or coverage<.65:
        return fit["step"],False,fit["common_support"],fit["before"],fit["after"]
    costs=[robust_cost(x[common,0],w[common]) for x in trials]
    choose=min(range(len(costs)),key=lambda i:(costs[i],abs(offsets[i])))
    return offsets[choose],True,coverage,costs[0],costs[choose]


def experiment(maps,points,pose,axis,weak_seed,lateral,yaw,repair=False):
    v=np.cross([0.,0.,1.],axis)
    if np.linalg.norm(v)<.10:
        v=np.cross([0.,1.,0.],axis)
    v/=np.linalg.norm(v)
    R=Rotation.from_rotvec([0.,0.,yaw]).as_matrix()@pose[:3,:3]
    delta=weak_seed*axis+lateral*v
    xyz=points@R.T+pose[:3,3]+delta
    turns=(-.06,0.,.06)
    registered=[]
    timings=[]
    for layer in range(2):
        start=perf_counter()
        vals=[query(maps[layer],xyz+u*axis,axis) for u in turns]
        timings.append(perf_counter()-start)
        registered.append(vals)
    coarse,fine=registered[0][1],registered[1][1]
    cv,fv=valid(coarse),valid(fine)
    full=np.flatnonzero(cv&fv)
    if len(full)<60:
        return [],xyz,registered
    start=perf_counter()
    ic,mc=profile_information(coarse,registered[0][0],registered[0][2])
    jf,mf=profile_information(fine,registered[1][0],registered[1][2])
    info_time=perf_counter()-start
    # A5 uses a fine query shortlist selected from coarse support alone.
    eligibility=~cv | (np.nan_to_num(abs(coarse[:,1]))>=.12) | (np.nan_to_num(coarse[:,2])>.012)
    start=perf_counter()
    adaptive=[np.full_like(fine,np.nan) for _ in turns]
    for i,u in enumerate(turns):
        adaptive[i][eligibility]=query(maps[1],xyz[eligibility]+u*axis,axis)
    restricted_time=perf_counter()-start
    _,ma=profile_information(adaptive[1],adaptive[0],adaptive[2])
    budget=len(full)//2
    output=[]
    for method in ((NAMES[5],) if repair else NAMES):
        eligible=adaptive[1] if method==NAMES[5] else fine
        start=perf_counter()
        ids,fine_expr=choose(method,points,full,coarse,eligible,ic,jf,mc,ma if method==NAMES[5] else mf,budget)
        setup=perf_counter()-start
        origin=np.where((np.isin(np.arange(len(xyz)),ids[fine_expr]))[:,None],eligible,coarse)
        # Exactly one map expression for each retained source observation.
        for bound in (.12,.30):
            start=perf_counter()
            fit=solve(maps,xyz,points,axis,ids,fine_expr,origin,bound,cascade=method==NAMES[2])
            checked=False
            if repair:
                d,checked,support,c0,c1=repair_step(maps,xyz,points,axis,ids,fine_expr,origin,fit)
                if checked:
                    fit.update(step=d,accepted=bool(abs(d)>1.e-9 and c1<c0-1.e-12),common_support=support,
                               before=c0,after=c1,final_cost=c1,boundary=abs(d)>=bound-1.e-7)
            elapsed=perf_counter()-start
            output.append(dict(method="A5R_COMMON_PROFILE" if repair else method,repair_evaluated=checked,bound_m=bound,source_points=len(points),shared_points=len(full),
                selected_points=len(ids),fine_points=int(fine_expr.sum()),coarse_points=int((~fine_expr).sum()),
                fine_prequery_points=int(eligibility.sum()) if method==NAMES[5] else (0 if method==NAMES[0] else len(points)),
                info_proxy_mean=float(np.where(fine_expr,jf[ids],ic[ids]).mean()),
                coarse_query_s=timings[0], fine_query_s=(restricted_time if method==NAMES[5] else (0 if method==NAMES[0] else timings[1])),
                information_s=info_time if method in NAMES[3:6] else 0.,selection_s=setup,solve_s=elapsed,**fit))
    return output,xyz,registered
