"""Measure strong subspace preservation and hard-deadline candidate generation."""
import argparse
import json
import multiprocessing as mp
from pathlib import Path
from time import perf_counter

import numpy as np

from inherited import HERE, CONFIG, public_cases, read_pcd, transform, rows_at_source, blocks, vector, write
from core import Native, bounded_search, delta, protected, stratified, sweep6
from run import axes, geometry_pairs
from real_replay import local_map


def setup(case, p, geo, cfg):
    n, valid=geometry_pairs(p,geo,case.origin,cfg["geometry_correspondence_m"])
    J=rows_at_source(p,n,case.origin,cfg["geometry_scale_m_per_rad"])*valid[:,None]
    _, S,w=axes(J[valid],case,cfg["geometry_scale_m_per_rad"])
    group=blocks(p,cfg["spatial_block_m"])
    b=len(p)//2
    features=J@S
    size=np.maximum(np.sum(features**2,axis=0),1e-12)
    direction=np.argmax(features**2/size,axis=1)
    normal_type=np.argmax(abs(n),axis=1)
    labels=(group*5+direction)*3+normal_type
    priority=np.sum(features**2/size,axis=1)
    return J,S,w,group,labels,priority,b


def masks(J,S,w,group,labels,priority,b):
    # EAMC-inspired coverage with a separate strong eigen-direction / normal group.
    F=J@S
    H=F.T@F
    λ,U=np.linalg.eigh(H)
    A=(U/np.sqrt(np.maximum(λ,1e-12)))@U.T
    X=F@A
    select={"S0_FULL":np.arange(len(J)),
            "S1_GELFAND":sweep6(J,np.column_stack([w,S]),b),
            "S2_EAMC_DIRECTION":stratified(labels,priority,b),
            "S3_Q11":protected(J,S,group,b)}
    for fraction in (.50,.60,.70,.80,.90,1.00):
        ids=stratified(labels,priority,int(fraction*len(J)))
        if np.linalg.eigvalsh(X[ids].T@X[ids])[0]>=.65:
            select["S2_ADAPT_65"]=ids
            break
    if "S2_ADAPT_65" not in select:
        select["S2_ADAPT_65"]=select["S0_FULL"]
    return select, H, X


def generate(native, case, cfg, S,w, allidx, ids, arm):
    scale=cfg["geometry_scale_m_per_rad"]
    cap=np.full(5,cfg["strong_bound_m_equivalent_per_coordinate"])
    grid=np.array(cfg["weak_offsets_m_equivalent"])
    order=np.argsort(np.abs(grid),kind="stable")
    def pose(a,b):
        return case.origin@delta(S@a+w*b,scale)
    native.select(allidx if arm=="NATIVE_MULTI" else ids)
    fit_start=perf_counter()
    if arm!="NATIVE_MULTI":
        vs,_,it=bounded_search(lambda x:-native.score(pose(x,0.))[0],np.zeros(5),(-cap,cap),
                               cfg["strong_steps_m_equivalent"])
        yield dict(kind="strong",elapsed_s=perf_counter()-fit_start,pose=vector(pose(vs,0.)),
                   count=it)
    for ix in order:
        u=grid[ix]
        if arm=="NATIVE_MULTI":
            t,it,ok=native.fit(pose(np.zeros(5),u))
        else:
            x=vs
            if arm=="H1":
                x,_,_=bounded_search(lambda x:-native.score(pose(x,u))[0],vs,(-cap,cap),[.02])
            t,it,ok=pose(x,u),0,True
        score,count=native.score(t)
        if ok and count>=max(12,.20*(len(allidx) if arm=="NATIVE_MULTI" else len(ids))):
            yield dict(kind="candidate",offset=u,pose=vector(t),iters=it,elapsed_s=perf_counter()-fit_start,score=score)


def budget_worker(sink,native,case,cfg,args,arm,deadline):
    try:
        for r in generate(native,case,cfg,*args,arm):
            now=perf_counter()
            if now>=deadline:
                break
            sink.send((now,r))
    finally:
        sink.close()


def bounded(native,case,cfg,args,arm,allowance):
    # Parent kills an unfinished native fit at a single monotonic wall deadline.
    # Forked workers inherit the read-only preloaded map and common basis.
    ctx=mp.get_context("fork")
    hand,send=ctx.Pipe(duplex=False)
    t=perf_counter()
    deadline=t+max(0.,allowance)
    work=ctx.Process(target=budget_worker,args=(send,native,case,cfg,args,arm,deadline))
    work.start()
    send.close()
    out=[]
    try:
        while perf_counter()<deadline and hand.poll(max(0.,deadline-perf_counter())):
            mark,r=hand.recv()
            if mark<=deadline:
                out.append(dict(r,deadline_elapsed_s=mark-t))
    except EOFError:
        pass
    cancelled=work.is_alive() and perf_counter()>=deadline
    if cancelled:
        work.terminate()
    work.join()
    hand.close()
    return out,cancelled,perf_counter()-t


def main(library,out):
    out.mkdir(exist_ok=True,parents=True)
    cfg=json.loads((HERE.parent/"p64_r3_q11_strong_subspace_fine_geometric_discrimination/protocol.json").read_text())
    perf, preservation,wall=[],[],[]
    for c in public_cases(cfg):
        t0=perf_counter()
        p=read_pcd(c.scan)
        geo=local_map(c,p)
        native=Native(library,c.target,c.scan)
        init=perf_counter()-t0
        t=perf_counter()
        J,S,w,group,labels,priority,b=setup(c,p,geo,cfg)
        sel,H,X=masks(J,S,w,group,labels,priority,b)
        point_s=perf_counter()-t
        full=sel["S0_FULL"]
        for arm,ids in sel.items():
            start=perf_counter()
            h=S.T@(J[ids].T@J[ids])@S
            limited=list(generate(native,c,cfg,S,w,full,ids,"H0"))
            preservation.append(dict(case=c.name,arm=arm,count=len(ids),source_count=len(p),space_blocks=np.unique(group[ids]).size,
               strong_axis_retention=vector(h.diagonal()/H.diagonal()),strong_min_generalized=np.linalg.eigvalsh(X[ids].T@X[ids])[0],
               strong_retention_trace=np.trace(h)/np.trace(H),weak_retention=np.sum((J[ids]@w)**2)/max(np.sum((J@w)**2),1e-12),
               lower_bound_met=np.linalg.eigvalsh(X[ids].T@X[ids])[0]>=.65,
               basis_selection_s=point_s,map_and_source_setup_s=init,match_and_H0_wall_s=perf_counter()-start))
            perf.extend(dict(case=c.name,arm=arm,**r) for r in limited)
        for phase, subtract in (("SEARCH_ONLY",0.),("INCLUSIVE_ONLINE",point_s)):
            for arm in ("H0","H1","NATIVE_MULTI"):
                pts=sel["S3_Q11"]
                args=(S,w,full,pts)
                allowance=CONFIG["strong_wall_clock_s"]-subtract
                states,cancelled,elapsed=bounded(native,c,cfg,args,arm,allowance) if allowance>0 else ([],False,0.)
                base=dict(case=c.name,arm=arm,phase=phase,budget_s=CONFIG["strong_wall_clock_s"],main_process_wall_s=elapsed,
                          common_charged_s=subtract,search_allowance_s=max(0.,allowance),
                          terminated=cancelled,after_image_barrier=True,setup_s=init,common_basis_selection_s=point_s,
                          qualified_before_deadline=sum(t["kind"]=="candidate" for t in states))
                wall.append(dict(base,kind="summary"))
                wall.extend(dict(base,**r) for r in states)
        native.close()
    write(out/"STRONG_DIRECTION_BLIND.csv",preservation)
    write(out/"STRONG_CANDIDATES_BLIND.csv",perf)
    write(out/"EQUAL_WALL_CLOCK_BLIND.csv",wall)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("native",type=lambda p:Path(p).resolve())
    parser.add_argument("out",type=Path)
    a=parser.parse_args()
    main(a.native,a.out)
