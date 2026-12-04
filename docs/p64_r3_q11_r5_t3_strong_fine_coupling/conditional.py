"""Frozen conditional profile arms and exact strong/weak coupling diagnostics."""
import argparse
import json
from pathlib import Path
import os
import subprocess
from time import perf_counter

import numpy as np
from scipy.linalg import null_space
from scipy.optimize import minimize
from scipy.signal import find_peaks
from scipy.spatial.transform import Rotation

from fixture import call,pose,records,selection,write
from ndt_model import Grid
from representatives import convex_support,packed
from selection import arms,grouped_order,quota_labels

D=np.diag([1,1,1,.2,.2,.2])
SLOTS=(-.30,-.15,0.,.15,.30)
RNG=45101


def projected(grid,x,pts,S,w,assoc=None):
    f,g,h,A,c=grid.eval(x,pts,cells=assoc)
    return f,g@S,S.T@h@S,S.T@h@w,S.T@A@S,c


def parts(g,b,c,A):
    ix=np.triu_indices(5)
    return [g,np.c_[g,b[:,ix[0],ix[1]]],np.c_[g,b[:,ix[0],ix[1]],c],
            np.c_[g,b[:,ix[0],ix[1]],c,A[:,ix[0],ix[1]]]]


def fixed(g,x,points,S,cells,ids,weights=None):
    w=np.ones(len(ids))/len(ids) if weights is None else weights/weights.sum()
    def cost(s):
        f,d,_=g.eval(x+S@s,points[ids],1,cells=cells[ids])
        return float(w@f),w@d@S
    return minimize(cost,np.zeros(5),jac=True,bounds=[(-.12,.12)]*5,method="L-BFGS-B",
                    options=dict(ftol=1e-12,gtol=1e-7,maxiter=35))


def greedy(f,groups,q):
    """Match a group's feature centroid with a small deterministic candidate list."""
    ids=[]
    for j,k in enumerate(q):
        group=np.flatnonzero(groups==j)
        if not k:
            continue
        values=f[group]
        m=values.mean(0)
        values=(values-m)/np.maximum(values.std(0),1e-4)
        residual=np.zeros(values.shape[1])
        pool=np.arange(len(group))
        for i in range(k):
            stop=min(i+8,len(pool))
            turn=values[pool[i:stop]]+residual
            winner=i+np.argmin(np.einsum("ni,ni->n",turn,turn))
            pool[i],pool[winner]=pool[winner],pool[i]
            residual+=values[pool[i]]
        ids.extend(group[pool[:k]])
    return np.array(ids,dtype=int)


def trial(a,frame,scan,track,physical):
    st=perf_counter()
    dest=a.output/f"f{frame}"
    dest.mkdir(parents=True,exist_ok=True)
    x=pose(track[frame],"ndt")
    axis=np.asarray(json.loads(physical.get(frame,{}).get("weak_map_axis","[1,0,0]")),float)
    axis*=np.sign(axis[0]);axis/=np.linalg.norm(axis)
    w=np.r_[axis,[0.,0.,0.]]
    S=D@null_space(w[None,:])
    prefix=dest/"export"
    call(a,scan,"-","export",prefix=prefix)
    grid=Grid.load(prefix.with_suffix(".cells"),1.)
    points=np.loadtxt(prefix.with_suffix(".xyz"))
    n=len(points)
    t=perf_counter()
    f,g,h,c,A,assoc=projected(grid,x,points,S,w)
    data=parts(g,h,c,A)
    memo={"C0":(np.arange(n),None,0.),"C1":(None,None,0.),"C5":(None,None,0.)}
    for fraction in (.10,.25,.50):
        label=str(int(100*fraction))
        groups,q=quota_labels(points,int(n*fraction))
        for k,v in enumerate(data):
            begin=perf_counter()
            ids=greedy(v,groups,q)
            memo[f"P{k}_{label}"]=(ids,None,perf_counter()-begin)
        begin=perf_counter()
        ids=grouped_order(groups,q,np.random.default_rng(RNG).random(n))
        memo[f"RANDOM_{label}"]=(ids,None,perf_counter()-begin)
    begin=perf_counter()
    history=arms(points,n//4,(g,h,A))[0]["D5"]
    memo["C2"]=(history,None,perf_counter()-begin)
    begin=perf_counter()
    weak_scan=np.linspace(-2,2,81)
    curve=np.array([grid.eval(x+w*z,points,0)[0].mean() for z in weak_scan])
    second=find_peaks(-curve,prominence=.0008)[0]
    alternatives=sorted([i for i in second if abs(weak_scan[i])>.5],key=lambda i:curve[i])
    alternate=-1.85 if frame==1350 else (weak_scan[alternatives[0]] if alternatives else -1.)
    side=S@np.array([.025,0.,0.,.035,0.])
    poses=[x,x+w*alternate,x+.15*w,x+w*(alternate-.15),x+side,x+w*alternate-side]
    for name,P in (("C3",S),("C4",D)):
        matrices=[]
        for z in poses:
            f0,g0,b0,A0,_=grid.eval(z,points)
            matrices.append(packed(f0,g0@P,P.T@b0@P,P.T@A0@P))
        matrix=np.column_stack(matrices)
        ids,mass=convex_support(matrix)
        memo[name]=(ids,mass,perf_counter()-begin)
        begin=perf_counter()

    prep=perf_counter()-t
    jobs=[]
    for arm,(ids,mass,_) in memo.items():
        p="-"
        if ids is not None and arm!="C0":
            p=selection(dest/f"{arm}.txt",ids,np.ones(len(ids)) if mass is None else mass)
        for u in SLOTS+((-1.85,) if frame==1350 else ()):
            jobs.append((f"{arm}:{u}",scan,arm,p,x,axis,u))
    path=dest/"conditions.tsv"
    with path.open("w") as stream:
        for name,cloud,arm,p,base,aw,u in jobs:print(name,cloud,arm,p,*base,*aw,u,file=stream)
    env=dict(os.environ,LD_PRELOAD="/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0",OMP_NUM_THREADS="1")
    call0=subprocess.run([str(a.profile),str(a.target),str(path),"1"],env=env,text=True,capture_output=True,check=True)
    result={ln.split()[0]:np.fromstring(ln[len(ln.split()[0]):],sep=" ") for ln in call0.stdout.splitlines()}
    where=dest/"low_grid.tsv"
    with where.open("w") as stream:
        for u in SLOTS:print(f"C7:{u}",scan,"C0","-",*x,*axis,u,file=stream)
    call1=subprocess.run([str(a.profile),str(a.target),str(where),"2"],env=env,text=True,capture_output=True,check=True)
    result.update({ln.split()[0]:np.fromstring(ln[len(ln.split()[0]):],sep=" ") for ln in call1.stdout.splitlines()})
    row=[];coupling=[];ablate=[];coverage=[]
    base_hist=np.mean(h,axis=0)
    base_cross=c.mean(0)
    sf_nom=fixed(grid,x,points,S,assoc,np.arange(n))
    for arm,(ids,mass,sampling) in memo.items():
        stats=None
        if ids is not None:
            ws=np.ones(len(ids))/len(ids) if mass is None else mass
            stats=(ws@g[ids],np.einsum("n,nij->ij",ws,h[ids]),ws@c[ids])
        for u in SLOTS+((-1.85,) if frame==1350 else ()):
            r=result[f"{arm}:{u}"];native=result[f"C0:{u}"]
            delta=r[13:19]-native[13:19]
            translation=np.linalg.norm(delta[:3])
            angle=np.rad2deg((Rotation.from_euler("XYZ",r[16:19]).inv()*Rotation.from_euler("XYZ",native[16:19])).magnitude())
            q=grid.eval(r[13:19],points,0)[1]
            row.append(dict(frame=frame,arm=arm,u_m=u,n_points=int(r[0]),strong_translation_m=translation,
               angle_deg=angle,projected_kkt=r[2],objective=r[1],min_exact_Hss_eigen=r[5],
               native_calls=int(r[4]),strong_steps=int(r[3]),preparation_s=r[6]+(sampling if u==SLOTS[0] else 0.),profile_s=r[7],
               switch_rate=float(np.mean(np.any(q!=assoc,axis=1))),pose=json.dumps(r[13:19].tolist())))
            if stats is None or arm not in ("C0","C2","C3","C4","P0_25","P1_25","P2_25","P3_25"):
                continue
            gs,H,B=stats
            if np.linalg.eigvalsh(H)[0]<=0 or np.linalg.eigvalsh(base_hist)[0]<=0:
                continue
            s_full=-np.linalg.solve(base_hist,g.mean(0)+base_cross*u)
            s_sparse=-np.linalg.solve(H,gs+B*u)
            predicted=-np.linalg.solve(H,gs-g.mean(0)+(H-base_hist)@s_full+(B-base_cross)*u)
            slope=-np.linalg.solve(H,B)
            sf=fixed(grid,x+w*u,points,S,assoc,np.arange(n))
            ss=fixed(grid,x+w*u,points,S,assoc,ids,ws)
            d_fixed=ss.x-sf.x
            actual=np.linalg.lstsq(S,delta,rcond=None)[0]
            mu=np.linalg.eigvalsh(H)[0]
            coupling.append(dict(frame=frame,arm=arm,u_m=u,predicted=np.linalg.norm(predicted),
              fixed_change=np.linalg.norm(d_fixed),native_change=np.linalg.norm(actual),
              fixed_prediction_vector_error=np.linalg.norm(d_fixed-predicted),
              native_prediction_vector_error=np.linalg.norm(actual-predicted),
              quadratic_identity_residual=np.linalg.norm(predicted-(s_sparse-s_full)),min_Hss=mu,
              Hsw_norm=np.linalg.norm(B),slope_norm=np.linalg.norm(slope),
              quadratic_bound=(np.linalg.norm(gs-g.mean(0))+np.linalg.norm(H-base_hist,2)*np.linalg.norm(s_full)+np.linalg.norm(B-base_cross)*abs(u))/mu,
              fixed_success=sf.success and ss.success))
    for u in SLOTS:
        r=result[f"C7:{u}"];native=result[f"C0:{u}"];delta=r[13:19]-native[13:19]
        row.append(dict(frame=frame,arm="C7_GRID2",u_m=u,n_points=int(r[0]),strong_translation_m=np.linalg.norm(delta[:3]),
         angle_deg=np.rad2deg((Rotation.from_euler("XYZ",r[16:19]).inv()*Rotation.from_euler("XYZ",native[16:19])).magnitude()),
         projected_kkt=r[2],objective=r[1],min_exact_Hss_eigen=r[5],native_calls=int(r[4]),strong_steps=int(r[3]),
         preparation_s=r[6],profile_s=r[7],switch_rate="",pose=json.dumps(r[13:19].tolist())))
    for arm in sorted({r["arm"] for r in row}):
        subset=[r for r in row if r["arm"]==arm]
        ok=[r for r in subset if r["strong_translation_m"]<=.020 and r["angle_deg"]<=.2]
        choice=min(subset,key=lambda v:v["objective"])
        native_choice=min([r for r in row if r["arm"]=="C0"],key=lambda v:v["objective"])
        ablate.append(dict(frame=frame,arm=arm,n_points=subset[0]["n_points"],slots=len(subset),passing=len(ok),
          strong_max_m=max(r["strong_translation_m"] for r in subset),max_rotation_deg=max(r["angle_deg"] for r in subset),
          mean_kkt=np.mean([r["projected_kkt"] for r in subset]),profile_wall_s=sum(r["profile_s"]+r["preparation_s"] for r in subset)))
        coverage.append(dict(frame=frame,arm=arm,slots=len(subset),nominal_primary_u_m=choice["u_m"],
          native_primary_u_m=native_choice["u_m"],primary_relative_offset_m=abs(choice["u_m"]-native_choice["u_m"]),
          native_primary_within_025=abs(choice["u_m"]-native_choice["u_m"])<=.25,
          native_secondary_from_weak_line_m=alternate,independent_mode_confirmed=frame==1350 or bool(alternatives),
          true_pose="UNAVAILABLE"))
    for name,table in (("conditional",row),("coupling",coupling),("features",ablate),("coverage",coverage)):
        write(dest/(name+".csv"),table)
    (dest/"context.json").write_text(json.dumps(dict(frame=frame,pose=x.tolist(),axis=axis.tolist(),u=list(SLOTS),
          weak_alternate=float(alternate),weak_actual_mode=bool(alternatives) or frame==1350,
          weak_line=curve.tolist(),prep_s=prep,total_s=perf_counter()-st))+"\n")
    print(frame,n,len(row),f"{perf_counter()-st:.1f}s",flush=True)


def control():
    H=np.diag([2.,3.,4.,5.,6.])
    gs=np.zeros(5)
    w=np.array([1.,0.,0.,0.,0.])
    u=.25
    full=-np.linalg.solve(H,gs+w*u)
    sparse=-np.linalg.solve(H,gs-w*u)
    assert abs(np.linalg.norm(full-sparse)-.25)<1e-12
    return dict(Hss_equal=True,gs_equal=True,u=u,strong_difference=float(np.linalg.norm(full-sparse)))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for arg in ("probe","profile","target","trajectory","physical","scans","output"):p.add_argument(arg,type=Path)
    p.add_argument("frames",nargs="+",type=int)
    a=p.parse_args()
    a.output.mkdir(parents=True,exist_ok=True)
    (a.output/"quadratic_control.json").write_text(json.dumps(control(),indent=2)+"\n")
    hist={int(r["frame"]):r for r in records(a.trajectory)}
    geometry={int(r["frame"]):r for r in records(a.physical)}
    for frame in a.frames:trial(a,frame,a.scans/f"scan{frame}.pcd",hist,geometry)
