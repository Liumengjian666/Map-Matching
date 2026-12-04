"""Map-guided positive geometry with pairwise support and explicit unknowns."""
from pathlib import Path
from time import perf_counter

import numpy as np
from scipy.optimize import minimize_scalar
from surface import Bank, read_pcd, pcd, write, rows, transform, blocks, subsample, chart, delta, voxel, quota_random


def flatten(p):
    return ";".join(map(str,np.asarray(p).ravel()))


def clipped(v):
    return np.minimum(np.asarray(v)**2,.10**2)/.10**2


def fits(z,p,t,pred,w,arm,weights,use,solve=True):
    ix=np.flatnonzero(use & z["hit"])
    x=chart(pred,t,5.)
    def f(s):
        o=pred@delta(x+w*s,5.)
        e=transform(p[ix],o)-z["q"][ix]
        er=np.einsum("ij,ij->i",e,z["n"][ix])
        if arm=="F4":
            bg=np.einsum("ij,ij->i",e,z["base"][ix])
            return .65*clipped(er)+.35*clipped(bg)
        return clipped(er)
    vals=np.ones(len(p))
    u=0.
    if solve and len(ix)>=8:
        obj=lambda a:float(weights[ix]@f(a))
        grid=np.linspace(-.04,.04,7)
        k=int(np.argmin([obj(v) for v in grid]))
        lo,hi=grid[max(0,k-1)],grid[min(6,k+1)]
        r=minimize_scalar(obj,bounds=(lo,hi),method="bounded",options={"xatol":.0005})
        u=min((0.,grid[k],r.x),key=obj)
    vals[ix]=f(u)
    return pred@delta(x+w*u,5.),vals,u


def map_difference(bank,poses,w,source,pred,mode,rewards):
    t=perf_counter()
    all_=[bank.visible(source,T) for T in poses]
    n=len(source)
    f=np.stack([z["detail"] for z in all_])
    hit=np.stack([z["hit"] for z in all_])
    stable=hit.sum(0)
    physical=np.zeros(n)
    spread=np.zeros(n)
    priorities=np.zeros(n)
    base_similar=np.zeros(n,bool)
    # Compare supported surfaces in source coordinates. Missing overlap contributes no difference.
    anchor=chart(pred,poses[0],5.)
    deriv=(transform(source,pred@delta(anchor+w*.001,5.))-
           transform(source,pred@delta(anchor-w*.001,5.)))/.002
    for z in all_:
        local=np.einsum("ij,ij->i",z["n"],deriv)
        base=np.einsum("ij,ij->i",z["base"],deriv)
        base_e=np.einsum("ij,ij->i",z["p"]-z["q"],z["base"])
        priorities+=np.where(z["hit"],.65*local**2*(abs(z["e"])<.10)+.35*base**2*(abs(base_e)<.10),0.)
    representatives=[int(np.argmax(np.where(mode==m,rewards,-np.inf))) for m in np.unique(mode)]
    for index,a in enumerate(representatives):
        za=all_[a]
        for b in representatives[index+1:]:
            zb=all_[b]
            good=za["hit"]&zb["hit"]&(za["detail"]|zb["detail"])
            if not good.any():
                continue
            i=np.flatnonzero(good)
            na=za["n"][i]@poses[a,:3,:3]
            nb=zb["n"][i]@poses[b,:3,:3]
            ba=za["base"][i]@poses[a,:3,:3]
            bb=zb["base"][i]@poses[b,:3,:3]
            angle=abs(np.einsum("ij,ij->i",na,nb))
            nb_angle=abs(np.einsum("ij,ij->i",ba,bb))
            magnitude=abs(abs(za["hm"][i])-abs(zb["hm"][i]))
            base_similar[i] |= nb_angle>=.90
            # A real stable neighboring surface and fine-scale counterpart
            # orient the comparison; no invented conflict for absence.
            diff=np.maximum(magnitude/.04,(1-angle)/.22)
            finite=np.isfinite(diff)
            spread[i[finite]]=np.maximum(spread[i[finite]],diff[finite])
            phy=(nb_angle>=.9)&((magnitude>=.022)|(angle<=.88))
            physical[i[phy]]=np.maximum(physical[i[phy]],diff[phy])
    return all_,f,stable,physical,spread,priorities/np.maximum(stable,1),base_similar,perf_counter()-t


def pool_select(p,valid,priority,physical,random_seed=45101):
    s=np.flatnonzero(valid)
    masks={"D0":s}
    if len(s)<4:
        return masks
    k=len(s)//2
    order=np.argsort(-priority[s],kind="stable")[:k]
    lab=blocks(p[s],.55)
    masks.update(D1=s[voxel(p[s],k)],D2=s[quota_random(lab,order,np.random.default_rng(random_seed))],
                 D3=s[order])
    if (physical[s]>0).sum()>=8:
        quotas=np.bincount(lab[order],minlength=lab.max()+1)
        def within_quota(score):
            ix=np.lexsort((np.arange(len(s)),-score[s],lab))
            counts=np.bincount(lab,minlength=len(quotas))
            rank=np.arange(len(s))-np.repeat(np.r_[0,np.cumsum(counts[:-1])],counts)
            return s[ix[rank<quotas[lab[ix]]]]
        masks["D4"]=within_quota(physical)
        masks["D5"]=within_quota(physical*np.sqrt(priority))
    return masks


def choose(event,scan,bank,enabled="D0",query="raw",audit=False,random_seed=45101):
    t0=perf_counter()
    table=np.loadtxt(event/"slots.tsv",ndmin=2)
    mode=table[:,0].astype(int)
    poses=table[:,4:].reshape(-1,4,4)
    anchor=int((event/"base.txt").read_text()) if (event/"base.txt").exists() else int(np.argmax(table[:,2]))
    pred=np.loadtxt(event/"pred.tsv").reshape(4,4)
    weak=np.loadtxt(event/"axis.tsv")
    cloud=read_pcd(scan)
    radius=np.linalg.norm(cloud,axis=1)
    src=np.flatnonzero((radius>.42)&(radius<8.))
    if query=="070":
        _,ix=np.unique(np.floor(cloud[src]/.07),axis=0,return_index=True)
        src=src[np.sort(ix)]
    p=cloud[src]
    labels=blocks(p,.24)
    evidence,detail,count,physical,spread,priority,similar,search_s=map_difference(bank,poses,weak,p,pred,mode,table[:,2])
    coverage=any(z["coverage"] for z in evidence)
    legal=count>=1
    # Frozen source-side presence and constant weights. Both candidates must
    # explain the same IDs for any comparison; require only one fine label.
    on=detail.any(0)
    masks=pool_select(p,legal&on,priority,physical,random_seed)
    w=np.ones(len(p))
    tsel=perf_counter()
    ranking=[];pairs=[];corr=[]
    actual_winner=None
    selection="D5" if enabled=="D5J" else enabled
    variants=[("F4",selection)] if not audit else [("F2","ALL"),("F3","D0")]+[("F4",f"D{i}") for i in range(6)]
    for model,arm in variants:
        if arm=="ALL":
            ids=np.flatnonzero(legal)
        elif arm not in masks:
            ranking.append(dict(model=model,arm=arm,status="INSUFFICIENT_PHYSICAL_COMPARATORS"))
            continue
        else:
            ids=masks[arm]
        use=np.zeros(len(p),bool);use[ids]=1
        reports=[fits(z,p,T,pred,weak,model,w,use) for T,z in zip(poses,evidence)]
        wins=np.zeros(len(poses),int)
        score=np.zeros(len(poses))
        counts=np.zeros(len(poses),int)
        against=np.zeros(len(poses),int)
        for i,(z,(_,r,_)) in enumerate(zip(evidence,reports)):
            a=use&z["hit"]
            counts[i]=len(np.unique(labels[a]))
            # Diagnostic per-candidate score. No admission based on this quantity alone.
            score[i]=np.mean(1.-r[a]) if a.any() else 0.
        best=[]
        for m in np.unique(mode):
            a=np.flatnonzero(mode==m)
            # See support shape before selecting a representative. Same-mode
            # refinements remain bounded in the same prediction chart.
            i=max(a,key=lambda k:(counts[k]>=4,score[k],counts[k],table[k,2]))
            best.append(int(i))
        for v,i in enumerate(best):
            zi=evidence[i]
            for j in best[v+1:]:
                zj=evidence[j]
                ok=use&zi["hit"]&zj["hit"]
                if model!="F2":
                    ok &= zi["detail"]|zj["detail"]
                lab=labels[ok]
                n=len(np.unique(lab))
                if n<4 or ok.sum()<8:
                    pairs.append(dict(model=model,arm=arm,first=i,second=j,common_blocks=n,
                                      common_rays=int(ok.sum()),state="ABSTAIN",difference=""))
                    continue
                vi=reports[i][1][ok]
                vj=reports[j][1][ok]
                ids_lab=np.unique(lab)
                si=np.mean([1.-np.mean(vi[lab==l]) for l in ids_lab])
                sj=np.mean([1.-np.mean(vj[lab==l]) for l in ids_lab])
                result="TIE"
                if si>1.10*sj and counts[i]>=4:
                    wins[i]+=1;against[j]+=1;result="FIRST"
                elif sj>1.10*si and counts[j]>=4:
                    wins[j]+=1;against[i]+=1;result="SECOND"
                pairs.append(dict(model=model,arm=arm,first=i,second=j,common_blocks=n,common_rays=int(ok.sum()),
                                  state=result,difference=si-sj))
        accepted=None
        if len(best)==1 and counts[best[0]]>=4:
            i=best[0]
            # In a single basin the update is a local supported refinement.
            if len(np.flatnonzero(evidence[i]["hit"]&use))>=8:
                accepted=i
        elif len(best)>1:
            hit=[i for i in best if wins[i]==len(best)-1]
            if len(hit)==1:
                accepted=hit[0]
        order=sorted(range(len(poses)),key=lambda i:(-(i==accepted),-wins[i],against[i],-score[i],-counts[i],-table[i,2]))
        for rank,i in enumerate(order,1):
            Z,r,u=reports[i]
            zi=evidence[i]
            v=use&zi["hit"]
            ranking.append(dict(model=model,arm=arm,index=i,mode=mode[i],rank=rank,score=score[i],blocks=counts[i],
                                pairs=int(v.sum()),base_support=int((v&~zi["detail"]).sum()),delta_u=u,
                                selected=i==accepted,pose=flatten(Z),status="ADMITTED" if i==accepted else "DIAGNOSTIC"))
        if model=="F4" and arm==selection:
            i=order[0]
            t,loss,u=reports[i]
            z=evidence[i]
            for j in np.flatnonzero(use&z["hit"]):
                ps=transform(p[j:j+1],t)[0]
                corr.append(dict(source_id=src[j],target_id=z["targets"][j],tile=bank.tiles[z["tiles"][j]]["file"],
                    detail=bool(z["detail"][j]),source=flatten(ps),map_point=flatten(z["q"][j]),
                    surface_normal=flatten(z["n"][j]),base_normal=flatten(z["base"][j]),map_signed_offset=z["hm"][j],
                    scan_signed_offset=z["hm"][j]+(ps-z["q"][j])@z["base"][j],
                    roughness_m=z["rough"][j],admitted=i==accepted))
            if use.any():
                pcd(event/"retained.pcd",transform(p[use],t))
            if (on&~use).any():
                pcd(event/"removed.pcd",transform(p[on&~use],t))
            mask=use&z["hit"]
            if mask.any():
                pcd(event/"matches_scan.pcd",transform(p[mask],t))
                pcd(event/"matches_map.pcd",z["q"][mask])
            if accepted is not None:
                if enabled=="D5J":
                    from match import coupled
                    from types import SimpleNamespace
                    from scipy.spatial import cKDTree
                    length=np.r_[0,np.cumsum([len(tile["p"]) for tile in bank.tiles])]
                    points=np.concatenate([tile["p"] for tile in bank.tiles])
                    normals=np.concatenate([tile["normal"] for tile in bank.tiles])
                    aux=SimpleNamespace(p=points,n=normals,tree=cKDTree(points))
                    a=np.flatnonzero(use&z["hit"])
                    b=z["targets"][a]+length[z["tiles"][a]]
                    t=coupled(dict(p=p),aux,pred,t,weak,a,b,"J4")
                actual_winner=(i,t)
                (event/"winner.tsv").write_text(f"{i} "+" ".join(map(str,t.ravel()))+"\n")
    if pairs:
        write(event/"pairwise.csv",pairs)
    write(event/"ranking.csv",ranking)
    if corr:
        write(event/"matches.csv",corr)
    write(event/"summary.csv",[dict(query=query,source_points=len(p),observed=int(legal.sum()),
        target_detail_ids=int(on.sum()),same_base_pair_ids=int(similar.sum()),two_sided_ids=int((count>=2).sum()),
        supported_difference_ids=int((physical>0).sum()),unknown_ids=int((count==0).sum()),baseline=anchor,
        slots=len(poses),modes=len(np.unique(mode)),tiles_with_nearby_return=int(coverage),map_query_s=search_s,
        selection_refine_s=perf_counter()-tsel,wall_s=perf_counter()-t0,
        status="ADMITTED" if actual_winner else ("OUTSIDE_CACHED_VIEW" if not coverage else "ABSTAIN"))])
