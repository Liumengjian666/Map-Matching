"""Offline point selection and native re-matching on frozen corridor observations."""
import argparse
import csv
import json
import os
from pathlib import Path
import subprocess
from time import perf_counter

import numpy as np
from scipy.linalg import eigvalsh, null_space
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

from ndt_model import Grid, derivatives
from selection import arms
from verify_theory import derivative_rows, write


D = np.diag([1,1,1,.2,.2,.2])


def pose(row,prefix):
    mat=np.array([[float(row[f"{prefix}{i}{j}"]) for j in range(4)] for i in range(3)])
    return np.r_[mat[:,3],Rotation.from_matrix(mat[:,:3]).as_euler("XYZ")]


def local(grid, pts, basis, center, selected, cells=None, start=None, weights=None):
    p=pts[selected]
    def objective(v):
        f,g,_=grid.eval(center+basis@v,p,1,cells=cells)
        if weights is None:
            return f.mean(),g.mean(0)@basis
        return weights@f/weights.sum(), (weights@g)@basis/weights.sum()
    initial=np.zeros(basis.shape[1]) if start is None else np.clip(start,-.16,.16)
    return minimize(objective,initial,jac=True,method="L-BFGS-B",
                    bounds=[(-.16,.16)]*basis.shape[1],
                    options=dict(maxiter=16,ftol=1e-12,gtol=1e-6,maxls=10))


def proj_terms(grid, x, pts, basis):
    f,g,b,a,c=grid.eval(x,pts)
    return f,g@basis,basis.T@b@basis,basis.T@a@basis,c


def readrows(path):
    with path.open() as f:return list(csv.DictReader(f))


def native_call(args, scan, case, label, mode, resolution=1., source_leaf=.1,target_leaf=0.):
    command=[str(args.probe),str(args.map),str(resolution),str(target_leaf),str(scan),str(source_leaf),
             str(case),mode,str(label)]
    env=dict(os.environ,OMP_NUM_THREADS="1",LD_PRELOAD="/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0")
    result=subprocess.run(command,env=env,check=True,text=True,capture_output=True)
    if result.stderr.strip():
        with (args.output/"native_warnings.log").open("a") as f:
            print(scan,mode,result.stderr,file=f)
    return {line.split()[0]:np.asarray(line.split()[1:],float) for line in result.stdout.splitlines()}


def curve(grid, points, x, axis):
    table=[]
    for shift in np.linspace(-2.,2.,81):
        f,_=grid.eval(x+np.r_[axis*shift,[0.,0.,0.]],points,0)
        table.append(-f.sum())
    a=np.asarray(table)
    peaks=np.flatnonzero((a[1:-1]>a[:-2])&(a[1:-1]>a[2:]))+1
    return a,peaks


def experiment(args):
    args.output.mkdir(parents=True,exist_ok=True)
    trajectory={int(r["frame"]):r for r in readrows(args.trajectory)}
    scan_results=[]; validation=[]; multi=[]; grid_results=[]; grid_curves=[]
    axis1350=None
    if args.physical:
        axis1350=np.array(json.loads(next(r for r in readrows(args.physical) if r["frame"]=="1350")["weak_map_axis"]))
    for frame in args.frames:
        scan=args.scans/f"scan{frame}.pcd"
        if not scan.exists():
            print(f"pending raw frame {frame}",flush=True)
            continue
        case=args.output/f"f{frame}"
        case.mkdir(exist_ok=True)
        base_row=trajectory[frame]
        center=pose(base_row,"state")
        initial=pose(base_row,"pred")
        matrix=np.array([[float(base_row[f"state{i}{j}"]) for j in range(4)] for i in range(4)])
        np.savetxt(case/"baseline_pose.tsv",matrix)
        with (case/"query.tsv").open("w") as f: print("base",*center,file=f)
        record=native_call(args,scan,case/"query.tsv",case/"base","export")
        points=np.loadtxt(case/"base.xyz",ndmin=2)
        grid=Grid.load(case/"base.cells",1.)
        f,g,b,a,c=grid.eval(center,points)
        root_a=a.sum(0)
        scaled=D.T@root_a@D
        schur=scaled[:3,:3]-scaled[:3,3:]@np.linalg.pinv(scaled[3:,3:],hermitian=True)@scaled[3:,:3]
        axis=np.linalg.eigh(schur)[1][:,0]
        if axis[0]<0:axis=-axis
        if frame==1350 and axis1350 is not None:axis=axis1350
        v=null_space(np.r_[axis,0.,0.,0.][None,:])
        basis=D@v
        validation+=derivative_rows(grid,points,center,f"fusionportable_{frame}",record["base"])
        original=np.arange(len(points))
        sol=local(grid,points,basis,center,original)
        x0=center+basis@sol.x
        baseline=proj_terms(grid,x0,points,basis)
        f0,g0,b0,a0,c0=baseline
        reference_a=a0.sum(0)
        weak_x=center+np.r_[axis*(-1.85),[0.,0.,0.]]
        other=proj_terms(grid,weak_x,points,basis) if frame==1350 else None
        if frame in (0,300,1350,1370,1410):
            for label,res,tleaf,sleaf in (("HIGH_GRID",.5,0.,.1),("NATIVE",1.,0.,.1),
                                          ("LOW_GRID",2.,0.,.1),("TARGET_LEAF_ONLY",1.,.25,.1),
                                          ("SOURCE_LEAF_ONLY",1.,0.,.20)):
                stamp=perf_counter()
                if label=="NATIVE":
                    gm,pp=grid,points
                else:
                    prefix=case/label
                    native_call(args,scan,case/"query.tsv",prefix,"export",res,sleaf,tleaf)
                    gm,pp=Grid.load(prefix.with_suffix(".cells"),res),np.loadtxt(prefix.with_suffix(".xyz"))
                ans=local(gm,pp,basis,center,np.arange(len(pp)))
                xres=center+basis@ans.x
                _,_,bb,aa,_=proj_terms(gm,xres,pp,basis)
                y,peaks=curve(gm,pp,xres,axis)
                shift=np.linspace(-2,2,len(y))
                grid_results.append(dict(frame=frame,configuration=label,gaussian_grid_m=res,
                  target_leaf_m=tleaf,source_leaf_m=sleaf,n=len(pp),relative_strong_change_scaled=np.linalg.norm(ans.x-sol.x),
                  relative_translation_m=np.linalg.norm((xres-x0)[:3]),relative_rotation_deg=np.rad2deg(np.linalg.norm((xres-x0)[3:])),
                  proxy_min_eigen=np.linalg.eigvalsh(aa.sum(0))[0],exact_min_eigen=np.linalg.eigvalsh(bb.sum(0))[0],
                  weak_reward_peak_shift_m=shift[np.argmax(y)],peak_offsets_m=str(shift[peaks].tolist()),
                  peak_relative_reward=str((y[peaks]/y.max()).tolist()),success=ans.success,seconds=perf_counter()-stamp))
                grid_curves.extend(dict(frame=frame,configuration=label,offset_m=u,reward=z) for u,z in zip(shift,y))
        world,j,_=derivatives(x0,points,1)
        del world
        nearest=c0[:,0]
        nearest=np.where(nearest>=0,nearest,np.max(c0,axis=1))
        normal=np.linalg.eigh(grid.precision[nearest])[1][:,:,-1]
        normal[nearest<0]=0.
        geometric=np.einsum("ni,nij->nj",normal,j)@D
        masks=[("D0",1.,original,0.,None)]
        for fraction in args.fractions:
            start=perf_counter()
            options,lab=arms(points,int(len(points)*fraction),(g0,b0,a0),
                              None if other is None else other[1:4],geometric)
            share_time=(perf_counter()-start)/len(options)
            masks.extend((name,fraction,ids,share_time,lab) for name,ids in options.items())
        with (case/"matches.tsv").open("w") as m:
            for k,(_,_,use,_,_) in enumerate(masks):
                where=case/f"select{k}.txt"
                if k:np.savetxt(where,use,fmt="%d")
                print(k,*initial,where if k else "-",file=m)
        matched=native_call(args,scan,case/"matches.tsv",case/"unused","align")
        native_ref=matched["0"][2:].reshape(3,4)
        for k,(arm,frac,ids,seconds,lab) in enumerate(masks):
            start=perf_counter()
            h=b0[ids].sum(0)
            gg=g0[ids].sum(0)
            pred=-np.linalg.solve(h,gg) if np.linalg.eigvalsh(h)[0]>1e-10 else np.full(5,np.nan)
            opt_fixed=local(grid,points,basis,x0,ids,cells=c0[ids])
            opt=local(grid,points,basis,x0,ids)
            if not opt.success:
                alternative=local(grid,points,basis,x0,ids,start=opt_fixed.x)
                if alternative.fun < opt.fun:
                    opt=alternative
            native=matched[str(k)][2:].reshape(3,4)
            constrained_dx=basis@opt.x
            nrot=(Rotation.from_matrix(native_ref[:,:3]).inv()*Rotation.from_matrix(native[:,:3])).magnitude()
            strong_translation=np.linalg.norm(constrained_dx[:3])
            strong_rotation=np.rad2deg(np.linalg.norm(constrained_dx[3:]))
            pred_dx=basis@pred
            relocated=grid.eval(x0+constrained_dx,points[ids],0)[1]
            fraction_reassociated=np.mean(np.any(relocated!=c0[ids],axis=1))
            scan_results.append(dict(frame=frame,arm=arm,fraction=frac,total=len(points),retained=len(ids),
              generalized_min_A=float(eigvalsh(a0[ids].sum(0),reference_a)[0]),min_exact_B=np.linalg.eigvalsh(h)[0],
              full_center_grad_norm=np.linalg.norm(g0.sum(0)),subset_grad_norm=np.linalg.norm(gg),
              prediction_vector=str(pred.tolist()),actual_vector=str(opt.x.tolist()),
              predicted_translation_m=np.linalg.norm(pred_dx[:3]),predicted_rotation_deg=np.rad2deg(np.linalg.norm(pred_dx[3:])),
              actual_translation_m=strong_translation,actual_rotation_deg=strong_rotation,
              error_scaled=np.linalg.norm(opt.x-pred),actual_scaled=np.linalg.norm(opt.x),
              fixed_actual_scaled=np.linalg.norm(opt_fixed.x),
              fixed_error_scaled=np.linalg.norm(opt_fixed.x-pred),fixed_solver_success=opt_fixed.success,
              requery_change_fraction=fraction_reassociated,constrained_success=opt.success,
              native_converged=int(matched[str(k)][0]),native_iterations=int(matched[str(k)][1]),
              native_translation_change_m=np.linalg.norm(native[:,3]-native_ref[:,3]),native_rotation_change_deg=np.rad2deg(nrot),
              native_weak_change_m=axis@(native[:,3]-native_ref[:,3]),
              local_source_spatial_groups="" if lab is None else len(np.unique(lab[ids])),
              subset_mean_reward=-f0[ids].mean(),selection_seconds_per_arm_share=seconds,
              constrained_evaluation_seconds=perf_counter()-start))
            if other is not None:
                fo,go,bo,ao,_=other
                hb=bo[ids].sum(0); gb=go[ids].sum(0)
                d0=np.linalg.solve(h,gg) if np.linalg.eigvalsh(h)[0]>1e-10 else np.full(5,np.nan)
                db=np.linalg.solve(hb,gb) if np.linalg.eigvalsh(hb)[0]>1e-10 else np.full(5,np.nan)
                actual_b=local(grid,points,basis,weak_x,ids)
                multi.append(dict(frame=frame,arm=arm,fraction=frac,retained=len(ids),
                 retention_base=eigvalsh(a0[ids].sum(0),a0.sum(0))[0],
                 retention_alt=eigvalsh(ao[ids].sum(0),ao.sum(0))[0],
                 minimum_exact_base=np.linalg.eigvalsh(h)[0],minimum_exact_alt=np.linalg.eigvalsh(hb)[0],
                 gradient_at_base=str(gg.tolist()),gradient_at_alt=str(gb.tolist()),
                 predicted_base=np.linalg.norm(d0),predicted_alt=np.linalg.norm(db),actual_alt=np.linalg.norm(actual_b.x),
                 base_mean_reward=-f0[ids].mean(),alt_mean_reward=-fo[ids].mean(),
                 full_margin=(fo-f0).mean(),subset_margin=(fo[ids]-f0[ids]).mean(),
                 ordering_reversed=np.sign((fo-f0).mean())!=np.sign((fo[ids]-f0[ids]).mean())))
        print(frame,len(points),"selection rows",len(scan_results),"full strong projected gradient",np.linalg.norm(g0.sum(0)),flush=True)
        write(args.output/"REAL_DERIVATIVES.csv",validation)
        write(args.output/"POSE_PERTURBATION_PREDICTION.csv",scan_results)
        if multi:write(args.output/"MULTI_HYPOTHESIS_CONSTRAINT_RESULTS.csv",multi)
        if grid_results:
            write(args.output/"RESOLUTION_CASES.csv",grid_results)
            write(args.output/"RESOLUTION_CURVES.csv",grid_curves)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("probe","map","scans","trajectory","output"):
        p.add_argument(name,type=Path)
    p.add_argument("--physical",type=Path)
    p.add_argument("--frames",nargs="+",type=int,default=[0,300,1350,1360,1370,1380,1390,1400,1410])
    p.add_argument("--fractions",nargs="+",type=float,default=[.25,.5,.75])
    experiment(p.parse_args())
