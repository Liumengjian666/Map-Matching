"""Equal-budget binary selection controls. This is a heuristic, not an exact solver."""
import numpy as np


def quota_labels(points, k):
    _, lab = np.unique(np.floor(points/2.).astype(int),axis=0,return_inverse=True)
    sizes = np.bincount(lab)
    exact = k*sizes/len(lab)
    quota = np.floor(exact).astype(int)
    ids = np.argsort(-(exact-quota),kind="stable")
    quota[ids[:k-quota.sum()]] += 1
    if k>=len(quota):
        for b in np.flatnonzero(quota==0):
            donor = np.argmax(quota)
            quota[donor]-=1
            quota[b]+=1
    return lab,quota


def grouped_order(lab,quota,rank_score):
    order=np.lexsort((np.arange(len(lab)),-rank_score,lab))
    counts=np.bincount(lab)
    rank=np.arange(len(lab))-np.repeat(np.r_[0,np.cumsum(counts[:-1])],counts)
    return np.sort(order[rank<quota[lab[order]]])


def voxel_equal(points,k):
    for leaf in (.15,.25,.4,.6,1.,1.5,2.,3.):
        _, ids=np.unique(np.floor(points/leaf).astype(int),axis=0,return_index=True)
        if len(ids)<=k:
            break
    if len(ids)>k:
        ids=ids[np.linspace(0,len(ids)-1,k,dtype=int)]
    if len(ids)<k:
        rest=np.setdiff1d(np.arange(len(points)),ids)
        ids=np.r_[ids,rest[np.linspace(0,len(rest)-1,k-len(ids),dtype=int)]]
    return np.sort(ids)


def invroot(h):
    e,v=np.linalg.eigh(h)
    return (v/np.sqrt(np.maximum(e,max(1e-9,e[-1]*1e-9))))@v.T


def pack(g,b,a):
    w=invroot(a.sum(0))
    ij=np.triu_indices(a.shape[1])
    blocks=[g@w, (w@a@w)[:,ij[0],ij[1]], (w@b@w)[:,ij[0],ij[1]]]
    return np.column_stack([v/ max(1e-8,np.linalg.norm(v-v.mean(0))) for v in blocks])


def balance(indices, lab, feature, seed=46011, passes=5000):
    rng=np.random.default_rng(seed)
    selected=np.zeros(len(lab),bool)
    selected[indices]=True
    k=len(indices)
    diff=feature[indices].sum(0)-k*feature.mean(0)
    groups=np.argsort(lab,kind="stable")
    cut=np.r_[0,np.cumsum(np.bincount(lab))]
    for _ in range(passes):
        i=rng.integers(len(lab))
        b=lab[i]
        j=groups[rng.integers(cut[b],cut[b+1])]
        if selected[i]==selected[j]:
            continue
        if not selected[i]:
            i,j=j,i
        d=feature[j]-feature[i]
        if (2*diff+d)@d < 0:
            diff+=d
            selected[i]=False
            selected[j]=True
    return np.flatnonzero(selected)


def arms(points,k,base,alternative=None,geometric=None):
    g,b,a=base
    lab,quota=quota_labels(points,k)
    whiten=invroot(a.sum(0))
    leverage=np.trace(whiten@a@whiten,axis1=1,axis2=2)
    curvature=grouped_order(lab,quota,leverage)
    stable=curvature
    if geometric is not None:
        eig,v=np.linalg.eigh(geometric.T@geometric)
        local=(geometric@v)**2/np.maximum(eig,1e-9)
        # Use the strongest rank achieved in any stability eigen-direction.
        scores=np.zeros(len(points))
        for j in range(local.shape[1]):
            order=np.argsort(-local[:,j],kind="stable")
            scores[order]=np.maximum(scores[order],1/(1+np.arange(len(points))))
        stable=grouped_order(lab,quota,scores)
    features=pack(g,b,a)
    output={"D1":voxel_equal(points,k),"D3":stable,"D4":curvature,
            "D5":balance(curvature,lab,features)}
    if alternative is not None:
        output["D6"]=balance(curvature,lab,np.c_[features,pack(*alternative)])
    for seed in (45101,45102,45103):
        output[f"D2_{seed}"]=grouped_order(lab,quota,np.random.default_rng(seed).random(len(points)))
    return output,lab
