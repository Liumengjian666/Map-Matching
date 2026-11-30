"""Physical block repeatability, limited new regions, and positive/negative controls."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial import cKDTree

from surface import HERE,Bank,cache_file,read_pcd,pcd,subsample,rows,write,transform,delta
from guided import choose
from assets import Q10,R1,Q8
from evaluate_r2 import read_reference,poses,interpolate,matrix_from

old=Path("/home/jian/p64_r3_q11_r1_ws/docs/p64_r3_q11_r1_visibility_aware_fine_geometry")
sys.path.append(str(old))
from synthetic_rays import scene, render, emissions
from make_tiles import REGIONS


def set_event(folder,t,axis,offsets=(-.5,0.,.5)):
    folder.mkdir(exist_ok=True,parents=True)
    slot=[np.r_[i,u,1. if u==0 else .9,100,(t@delta(u*axis,5.)).ravel()] for i,u in enumerate(offsets)]
    np.savetxt(folder/"slots.tsv",slot)
    np.savetxt(folder/"pred.tsv",t)
    np.savetxt(folder/"axis.tsv",axis)
    (folder/"base.txt").write_text(str(int(np.argmin(abs(np.array(offsets))))))


def synthetic(root):
    output=[]
    for case in ("C1","C2","C3","C5","C6"):
        t=root/f"controls/{case}"
        t.mkdir(parents=True,exist_ok=True)
        prior,real,gap=scene(case)
        rng,o,d,_=emissions(case,72137)
        z,good,_=render(real,o,d)
        p=o[good]+(z[good]+rng.normal(0,.003,good.sum()))[:,None]*d[good]
        out= t/"scene.npz"
        cloud=np.concatenate([r.points(.030) for r in prior])
        if gap is not None:
            mask=(abs(cloud[:,0])>.23)|(abs(cloud[:,2])>.74)|(cloud[:,1]<1.1)
            cloud=cloud[mask]
        cache_file(subsample(cloud,.030),np.zeros(3),out)
        pcd(t/"query.pcd",p)
        set_event(t,np.eye(4),np.array([1.,0.,0.,0.,0.,0.]))
        choose(t,t/"query.pcd",Bank([out]),audit=True)
        ranks=rows(t/"ranking.csv")
        for arm in ("D0","D1","D2","D3","D4","D5"):
            top=next((q for q in ranks if q["model"]=="F4" and q["arm"]==arm and q.get("rank")=="1"),None)
            output.append(dict(case=case,arm=arm,selected=top["selected"] if top else "",
                 offset_m=[-.5,0,.5][int(top["index"])] if top else "",support_blocks=top["blocks"] if top else 0))
    write(root/"SYNTHETIC_CONTROLS.csv",output)


def signatures(bank,p,t):
    z=bank.visible(p,t)
    mask=z["hit"]&z["detail"]
    return set(map(tuple,np.floor(z["q"][mask]/.22).astype(int))),int(mask.sum()),z["hit"].sum()


def block_test(root):
    prep=R1/"qualified/input_full"
    t,g=read_reference(Q10/"run/assets/exp18_corridor_lower_gallery_2_imu.txt")
    gt=poses(g)
    ext=np.array(json.loads((prep/"input_summary.json").read_text())["T_I_L"])
    reference=lambda ns: (lambda p:p@ext if p is not None else None)(interpolate(t,gt,ns))
    timeline=rows(Path("/home/jian/p64_r3_q11_r3_ws/run/r3/full/H0/trajectory.csv"))
    data=[]
    joint=[]
    for zone,(loc,r) in REGIONS.items():
        start=50 if zone=="platform_west" else 160
        group=[(i,reference(int(s["stamp_ns"]))) for i,s in enumerate(timeline) if i>=start]
        # Full reference is read only in this independent offline geometry experiment.
        if zone=="platform_west":
            frame=55
        else:
            frame=min((i for i,pos in group if pos is not None),
                      key=lambda i:np.linalg.norm(reference(int(timeline[i]["stamp_ns"]))[:3,3]-loc))
        known=reference(int(timeline[frame]["stamp_ns"]))
        bank=Bank([root/"tiles"/f"{zone}_035.npz"])
        pc=[]; past=[];true=[]
        for fi in range(frame-2,frame+1):
            cloud=read_pcd(prep/f"scan_{fi:04d}.pcd")
            pc.append(cloud)
            past.append(matrix_from(timeline[fi],"state"))
            true.append(reference(int(timeline[fi]["stamp_ns"])))
        sb,n,k=signatures(bank,pc[-1],known)
        if zone!="platform_west":
            audit=root/"new_regions"/zone
            # Controlled offline geometry only. The public reference picks
            # the footprint and defines the center of a small displacement test.
            set_event(audit,known,np.array([1.,0,0,0,0,0]),(-.25,0.,.25))
            choose(audit,prep/f"scan_{frame:04d}.pcd",bank,audit=True)
            (audit/"case.json").write_text(json.dumps(dict(case=zone,frame=frame,scope="REFERENCE_CENTERED_OFFLINE_GEOMETRY",
                                                         truth_slot=1))+"\n")
        result=[("A_RAW",sb,n,k),("A_070",*signatures(bank,subsample(pc[-1],.07),known))]
        # Compare relative inter-scan motion with the same central offline pose.
        aligned=lambda seq:np.concatenate([transform(p,np.linalg.solve(seq[-1],q)) for p,q in zip(pc,seq)])
        result.append(("B_CAUSAL_RELATIVE",*signatures(bank,aligned(past),known)))
        if all(x is not None for x in true):
            result.append(("C_REFERENCE_RELATIVE",*signatures(bank,aligned(true),known)))
            recent,a,b=signatures(bank,transform(pc[-2],np.linalg.solve(true[-1],true[-2])),known)
            result.append(("C_INDEPENDENT_PREVIOUS_SCAN",recent,a,b))
        for group,ids,n,k in result:
            un=ids|sb
            data.append(dict(case=zone,frame=frame,source=group,blocks=len(ids),detail_matches=n,legal_matches=k,
                             common_blocks=len(ids&sb),jaccard=(len(ids&sb)/len(un) if un else ""),
                             scope="OFFLINE_COMMON_REFERENCE_ANCHOR"))
    # GEODE snapshot-to-snapshot geometry. The prior is a measured scan
    # in its own frame; the historic distorted map is never scored.
    for name in ("G1","G2","G3"):
        folder=root/"geode"/name
        folder.mkdir(parents=True,exist_ok=True)
        scans=Q8/"inputs"/name
        a=read_pcd(scans/"scan_08.pcd")
        q=read_pcd(scans/"scan_10.pcd")
        fallback=rows(Q8/"native"/name/"trajectory.csv")
        matrix=np.linalg.solve(matrix_from(fallback[8],"state"),matrix_from(fallback[10],"state"))
        tile=folder/"snapshot.npz"
        cache_file(subsample(a,.035),np.zeros(3),tile)
        bank=Bank([tile])
        d0,n0,k0=signatures(bank,a,np.eye(4))
        for label,p,t_ in (("A_DENSITY",subsample(a,.07),np.eye(4)),("B_RELATIVE_ODOM",q,matrix)):
            d1,n,k=signatures(bank,p,t_)
            union=d0|d1
            data.append(dict(case="GEODE_"+name,frame=10,source=label,blocks=len(d1),detail_matches=n,legal_matches=k,
                             common_blocks=len(d0&d1),jaccard=(len(d0&d1)/len(union) if union else ""),
                             scope="RELATIVE_SNAPSHOT_ONLY_NO_ABSOLUTE_LABEL"))
    write(root/"STRUCTURE_REPEATABILITY.csv",data)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("root",type=Path)
    a=p.parse_args()
    synthetic(a.root)
    block_test(a.root)
