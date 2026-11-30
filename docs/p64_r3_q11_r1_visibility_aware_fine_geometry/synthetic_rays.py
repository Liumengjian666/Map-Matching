"""Finite rectangle corridor and reproducible directed emitted beams."""
from dataclasses import dataclass
from pathlib import Path
import argparse

import numpy as np

from inherited import CONFIG, pcd, write
from ray_model import Prediction, State, classify, costs, log_block_support, PointMap


@dataclass(frozen=True)
class Rect:
    axis: int
    coordinate: float
    lo: tuple
    hi: tuple
    feature: bool = False

    def intersection(self, origin, direction):
        dim = [j for j in range(3) if j != self.axis]
        with np.errstate(divide="ignore", invalid="ignore"):
            d = (self.coordinate-origin[:,self.axis])/direction[:,self.axis]
            point = origin[:,dim]+d[:,None]*direction[:,dim]
        in_plane = ((point>=np.array(self.lo)) & (point<=np.array(self.hi))).all(1)
        return np.where(in_plane & (d>.2),d,np.inf)

    def points(self, stride):
        n = [int(np.ceil((b-a)/stride))+1 for a,b in zip(self.lo,self.hi)]
        t = np.meshgrid(*(np.linspace(a,b,k) for a,b,k in zip(self.lo,self.hi,n)),indexing="ij")
        p = np.full((t[0].size,3), self.coordinate)
        p[:,[j for j in range(3) if j != self.axis]] = np.column_stack([v.ravel() for v in t])
        return p


def scene(case):
    base = [Rect(a,v,(-4.,-1.3),(4.,1.3)) for a in (1,2) for v in (-1.3,1.3)]
    boxes = []
    if case != "C2":
        shifts = np.arange(-3.,3.01,.50) if case=="C3" else [0.]
        for x in shifts:
            # 8 cm relief, 18 cm axial width, extends across several vertical feature blocks.
            boxes.append(Rect(1,1.22,(x-.09,-.55),(x+.09,.55),True))
            boxes.extend(Rect(0,x+dx,(1.22,-.55),(1.3,.55),True) for dx in (-.09,.09))
            boxes.extend(Rect(2,z,(x-.09,1.22),(x+.09,1.3),True) for z in (-.55,.55))
    before = base+boxes
    observed = before+[Rect(1,.86,(-.33,-.53),(.33,.53))] if case=="C4" else before
    missing = Rect(1,1.13,(-.22,-.72),(.22,.72)) if case=="C5" else None
    return before,observed,missing


def render(rects, origins, directions, missing=None):
    ds = np.stack([r.intersection(origins,directions) for r in rects])
    idx = np.argmin(ds,axis=0)
    d = np.min(ds,axis=0)
    good = np.isfinite(d)
    if missing is not None:
        good &= missing.intersection(origins,directions) > d
    feature = np.array([r.feature for r in rects])[idx]
    # Optional coverage masking simulates missing map regions, not free space.
    return d, good, feature


def emissions(case, seed):
    rng = np.random.default_rng(seed)
    n = 3600 if case!="C6" else 960
    az = rng.uniform(np.deg2rad(43),np.deg2rad(137),n)
    alt = rng.uniform(-.56,.56,n)
    if case=="C7":
        az[:n//3] = rng.uniform(.28,.55,n//3)
    direction = np.c_[np.cos(az)*np.cos(alt),np.sin(az)*np.cos(alt),np.sin(alt)]
    # The sensor translates longitudinally during its scan. Each beam retains its origin and time.
    times = np.linspace(0,.1,n,endpoint=False)
    origin=np.c_[times*.10,np.zeros(n),np.zeros(n)]
    return rng,origin,direction,times


def one(case, seed, out, validation, rankings,pairs, diagnostic):
    before, physical, missing = scene(case)
    rng, origin, direction, times = emissions(case, seed)
    ideal, valid, true_feature = render(physical,origin,direction)
    ray_origin, rays, t = origin[valid],direction[valid],times[valid]
    truth_depth=ideal[valid]
    z = truth_depth + rng.normal(0,.012 if case=="C7" else .003,valid.sum())
    source = ray_origin+z[:,None]*rays
    reveal, oracle, observed_y = [],[],[]
    for s in CONFIG["grid_m"]:
        depth, occupied, detail = render(before,ray_origin+[s,0.,0.],rays,missing)
        prediction=Prediction(depth,np.full(len(z),.018 if case=="C7" else .010),occupied,detail,occupied)
        state, gap=classify(z,prediction,True)
        reveal.append((prediction,state,gap))
        oracle.append(detail&occupied)
        observed_y.append(occupied)
    active = np.any(oracle,axis=0)
    ids=CONFIG["grid_m"]
    full = np.stack([~np.isinf(p.depth)&p.stable for p,_,_ in reveal])
    state = np.stack([s for _,s,_ in reveal])
    model_outputs = [costs(z,p,s,e,np.zeros(len(z),bool)) for p,s,e in reveal]
    for arm in ("V2","V3","V5"):
        mask = np.stack([x[0] for x in model_outputs])
        if arm!="V3":
            mask &= active
        objective = np.stack([x[1][arm] for x in model_outputs])
        score, wins, top, paired=log_block_support(source,mask,objective,ids)
        ordered = np.argsort(-wins,kind="stable")
        for rank,i in enumerate(ordered,1):
            rankings.append(dict(case=case,seed=seed,arm=arm,offset=ids[i],rank=rank,neutral_diagnostic=score[i],
                                 paired_wins=wins[i],given_top=top==i,status="AMBIGUOUS" if top is None else "SELECTED",
                                 correct=ids[i]==0))
        diagnostic.append(dict(case=case,seed=seed,arm=arm,selected="" if top is None else ids[top],
                               outcome="AMBIGUOUS" if top is None else "SELECTED",
                               offset_error_m="" if top is None else abs(ids[top]),active_source_rays=active.sum()))
        if arm=="V2":
            pairs.extend(dict(case=case,seed=seed,arm=arm,**r) for r in paired)
    for i,s in enumerate(ids):
        p,status,gap = reveal[i]
        count={name.name.lower(): int((status==name).sum()) for name in State}
        validation.append(dict(case=case,seed=seed,offset=s,emitted=len(times),observed=len(z),
                               complete_map=missing is None,unique_detail_source=int(true_feature[valid].sum()),
                               matched_control_occlusion=int((status==State.OCCLUDED).sum()),
                               clipped_missing_map=int((~p.covered).sum()),
                               **count))
    # Exercise the real finite point-map renderer against the analytic control.
    if seed==CONFIG["synth_development_seed"] and case in ("C1","C4","C5"):
        pts=np.concatenate([r.points(.028) for r in before])
        if missing is not None:
            pts=pts[~((abs(pts[:,0])<.22)&(abs(pts[:,2])<.72)&(pts[:,1]>1.12))]
        obs=PointMap(pts).cast(ray_origin,rays,z)
        exact= reveal[ids.index(0)][0]
        both=obs.stable & exact.stable
        validation.append(dict(case=case,seed=seed,offset=0,backend="POINT_MAP_VS_ANALYTIC",
                               observed=len(z),pointmap_hits=obs.stable.sum(),shared_hits=both.sum(),
                               depth_rmse_m=np.sqrt(np.mean((obs.depth[both]-exact.depth[both])**2)),
                               spurious_depth_when_exact_unknown=(obs.stable&~exact.stable).sum()))
    if seed==CONFIG["synth_holdout_seeds"][0] and case in ("C1","C4","C5"):
        vis=out/"vis"
        vis.mkdir(exist_ok=True)
        tag=vis/case
        for name in State:
            select=state[ids.index(.25) if case=="C1" else ids.index(0)]==name
            if select.any():
                pcd(tag.with_name(tag.name+"_"+name.name.lower()+".pcd"),source[select])
        pcd(tag.with_name(tag.name+"_actual_detail.pcd"),source[true_feature[valid]])
        np.savetxt(tag.with_name(tag.name+"_rays.tsv"),np.c_[t,ray_origin,rays,z,state.T],delimiter="\t",
                   fmt="%.8g",header="time_s\tox\toy\toz\tdx\tdy\tdz\tmeasured_m\tstate_0\tstate_1\tstate_2\tstate_3\tstate_4")


def run(out, mode):
    out.mkdir(exist_ok=True,parents=True)
    seed = [CONFIG["synth_development_seed"]] if mode=="dev" else CONFIG["synth_holdout_seeds"]
    validation, ranking, pairs, negative = [], [], [], []
    for s in seed:
        for i in range(1,8):
            one(f"C{i}",s,out,validation,ranking,pairs,negative)
    write(out/"SYNTHETIC_RAY_VALIDATION.csv",validation)
    write(out/"SYNTHETIC_RANKING.csv",ranking)
    write(out/"SYNTHETIC_PAIRWISE.csv",pairs)
    write(out/"NEGATIVE_CONTROL_RESULTS.csv",negative)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("out",type=Path)
    parser.add_argument("mode",choices=("dev","holdout"))
    a=parser.parse_args()
    run(a.out,a.mode)
