"""Finite sampled NDT objectives and nonnegative representative construction."""
import numpy as np
from scipy.optimize import linprog, nnls


def normalized(matrix):
    """Invertible per-coordinate scaling, dropping only exactly constant columns."""
    mean=matrix.mean(0)
    std=matrix.std(0)
    active=std>1e-13
    return (matrix[:,active]-mean[active])/std[active]


def convex_support(matrix):
    """Compress group means, then their original points, retaining convex mass."""
    data=normalized(matrix)
    n,d=data.shape
    support=np.arange(n)
    mass=np.full(n,1/n)
    atol=1e-8
    batch=max(8,2*(d+1))
    while len(support)>d+1:
        groups=np.array_split(np.arange(len(support)),min(batch,len(support)))
        centers=np.array([np.average(data[support[g]],axis=0,weights=mass[g]) for g in groups])
        totals=np.array([mass[g].sum() for g in groups])
        constraints=np.vstack((np.ones(len(groups)),centers.T))
        fit=linprog(np.linspace(0,1,len(groups)),A_eq=constraints,b_eq=constraints@totals,
                    bounds=(0,None),method="highs-ds",
                    options={"primal_feasibility_tolerance":atol,"dual_feasibility_tolerance":atol})
        if not fit.success:
            raise RuntimeError(f"convex compression failed: {fit.message}")
        selected=[(g,w/m) for g,w,m in zip(groups,fit.x,totals) if w>1e-12]
        keep=np.concatenate([g for g,_ in selected])
        if len(keep)>=len(support):
            raise RuntimeError("convex support failed to shrink")
        mass=np.concatenate([mass[g]*factor for g,factor in selected])
        support=support[keep]
    mass/=mass.sum()
    return support,mass


def fitted_subset(matrix, ids):
    """Fit weights on a frozen subset. Do not confuse with an exact coreset."""
    z=normalized(matrix)
    a=np.vstack((np.full(len(ids),10.),z[ids].T))
    objective=np.r_[10.,z.mean(0)]
    weights,_=nnls(a,objective,maxiter=10*len(ids))
    keep=weights>1e-12
    return ids[keep],weights[keep]/weights.sum()


def packed(f,g,b,a,with_cost=True):
    i,j=np.triu_indices(g.shape[1])
    blocks=(g,b[:,i,j],a[:,i,j])
    if with_cost:
        blocks=(f[:,None],)+blocks
    return np.column_stack(blocks)
