"""Numerical controls for aggregation, DIRECT7 derivatives and local perturbations."""
import argparse
import csv
from itertools import combinations
from pathlib import Path

import numpy as np
from scipy.optimize import nnls
from scipy.spatial.transform import Rotation

from ndt_model import Grid


def write(path, rows):
    with path.open("w") as fd:
        out=csv.DictWriter(fd, list(rows[0]), lineterminator="\n")
        out.writeheader()
        out.writerows(rows)


def load_map(path):
    with path.open("rb") as f:
        count = 0
        columns = 0
        for line in f:
            if line.startswith(b"FIELDS "):
                columns = len(line.split())-1
            if line.startswith(b"POINTS "):
                count = int(line.split()[1])
            if line == b"DATA binary\n":
                break
        else:
            raise ValueError("expected binary PCD")
        offset = f.tell()
    return np.memmap(path,mode="r",dtype="<f4",offset=offset,shape=(count,columns))[:,:3]


def moments(keys, terms):
    uk, ix = np.unique(keys,axis=0,return_inverse=True)
    out = np.empty((len(uk),terms.shape[1]))
    for j,col in enumerate(terms.T):
        out[:,j] = np.bincount(ix,weights=col,minlength=len(uk))
    return uk,out


def covariance(values, divisor):
    n = values[:,0,None,None]
    mu = values[:,1:4]/n[:,:,0]
    c = values[:,4:].reshape(-1,3,3)-n*mu[:,:,None]*mu[:,None,:]
    return mu,c/divisor(n)


def statistics(points,dataset):
    p=np.asarray(points,dtype=float)
    if not np.isfinite(p).all():
        p=p[np.isfinite(p).all(1)]
    z=np.column_stack((np.ones(len(p)),p,(p[:,:,None]*p[:,None,:]).reshape(-1,9)))
    fine=np.floor(p/.50).astype(int)
    a,b=moments(fine,z)
    rows=[]
    for h in (.5,1.,2.):
        k,v=moments(np.floor(p/h).astype(int),z)
        l,w=moments(a//round(h/.5),b)
        assert np.array_equal(k,l)
        ok=v[:,0]>=2
        for name,div in (("POPULATION",lambda n:n),("UNBIASED",lambda n:n-1)):
            u,c=covariance(v[ok],div)
            u2,c2=covariance(w[ok],div)
            rows.append(dict(dataset=dataset,grid_m=h,source_points=len(p),total_cells=len(k),cells_checked=len(u),
                         covariance_type=name,max_count_error=abs(v[:,0]-w[:,0]).max(),
                         max_mean_abs=abs(u-u2).max(),max_covariance_abs=abs(c-c2).max()))
    return rows


def derivative_rows(grid, points, x, label, native=None):
    f,g,b,_,association=grid.eval(x,points)
    sums=(f.sum(),g.sum(0),b.sum(0))
    output=[]
    ng,nh,nf = (np.nan,np.nan,np.nan)
    if native is not None:
        nf=abs(sums[0]+native[0])/max(1,abs(native[0]))
        ng=np.linalg.norm(sums[1]+native[1:7])/max(1,np.linalg.norm(native[1:7]))
        nh=np.linalg.norm(sums[2]+native[7:].reshape(6,6))/max(1,np.linalg.norm(native[7:]))
    for frozen in (True,False):
        for h in (1e-3,1e-4,1e-5):
            dg=[]; db=[]; switches=0
            for step in h*np.eye(6):
                fp,gp,cp=grid.eval(x+step,points,1,association if frozen else None)
                fm,gm,cm=grid.eval(x-step,points,1,association if frozen else None)
                dg.append((fp.sum()-fm.sum())/(2*h))
                db.append((gp.sum(0)-gm.sum(0))/(2*h))
                switches+=np.count_nonzero(np.any((cp!=association)|(cm!=association),axis=1))
            output.append(dict(case=label,association="FIXED" if frozen else "REQUERY",step=h,
                               gradient_relative=np.linalg.norm(dg-sums[1])/max(1,np.linalg.norm(sums[1])),
                               hessian_relative=np.linalg.norm(np.asarray(db).T-sums[2])/max(1,np.linalg.norm(sums[2])),
                               changed_point_axis_count=switches,native_reward_relative=nf,
                               native_gradient_relative=ng,native_hessian_relative=nh))
    return output


def controls(out, map_path, raw_path):
    rng=np.random.default_rng(103)
    # Same per-point curvature, radically different offsets after deletion.
    a=np.array([-1.,-1.,-.5,.5,1.,1.])
    rows=[]
    for ids in ([0,1,2],[0,2,3],[0,1,5],[0,1,2,3,4,5]):
        ids=np.array(ids); b=float(len(ids)); g=-float(a[ids].sum())
        rows.append(dict(case="1D_QUADRATIC",indices=str(ids.tolist()),curvature=b,
                         gradient=g,predicted=-g/b,actual=np.mean(a[ids])))
    exact=next((ids for n in range(1,len(a)+1) for ids in combinations(range(len(a)),n)
                if n>=2 and abs(np.mean(a[list(ids)]))<=.05))
    table=np.vstack((np.ones(3),a[[0,2,5]]))
    w,_=nnls(table,np.array([len(a),a.sum()]))
    assert np.max(abs(table@w-[len(a),a.sum()]))<1e-9

    sx=np.linspace(-3,3,18)
    flat=np.column_stack((np.zeros_like(sx),np.ones_like(sx),sx))
    end=np.array([[1,0,-1],[1,0,1.]])
    ranks={"wall_only":int(np.linalg.matrix_rank(flat)),
           "wall_plus_end_face":int(np.linalg.matrix_rank(np.vstack((flat,end))))}
    (out/"toy_exact.txt").write_text(f"1D exact minimum indices {exact}; weighted representative weights {w.tolist()}\n"
                                     f"2D corridor rank {ranks}\n")
    write(out/"quadratic_control.csv",rows)

    means=np.array([[x+.45,y+.5,z+.5] for x in range(-1,2) for y,z in [(0,0),(0,1)]])
    means[3] += [.18,.0,-.06]  # physical bump in this artificial 3D control
    p=means.repeat(10,axis=0)+rng.normal(0,.10,(60,3))
    grid=Grid(means,np.broadcast_to(np.diag([6,18,20.]),(6,3,3)),1.)
    write(out/"NDT_DERIVATIVE_VERIFICATION.csv",derivative_rows(grid,p,np.array([.025,.012,-.036,.03,.04,-.02]),"SYNTHETIC_3D_BUMP"))
    rows=statistics(load_map(map_path),"R5_FROZEN_TARGET")
    if raw_path is not None:
        raw=load_map(raw_path)
        center=np.array([74.,21.,.6])
        patches=[chunk[(abs(chunk-center)<=5).all(1)] for chunk in np.array_split(raw,64)]
        crop=np.concatenate(patches)
        if not len(crop):
            raise ValueError("empty Leica crop")
        rows+=statistics(crop,"LEICA_RAW_CROP_X74_Y21_Z0p6_HALF5M")
    write(out/"MULTIRESOLUTION_STATISTICS_VERIFICATION.csv",rows)
    path=out/"synthetic_bump_geometry.npz"
    np.savez(path,source=p,means=means)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("output",type=Path)
    p.add_argument("map",type=Path)
    p.add_argument("--raw-map",type=Path)
    a=p.parse_args()
    a.output.mkdir(parents=True,exist_ok=True)
    controls(a.output,a.map,a.raw_map)
