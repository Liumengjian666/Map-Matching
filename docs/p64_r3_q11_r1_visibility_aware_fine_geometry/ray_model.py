"""Conservative, first-supported finite-surface beam model."""
from dataclasses import dataclass
from enum import IntEnum

import numpy as np
from scipy.spatial import cKDTree

from inherited import CONFIG, blocks


class State(IntEnum):
    UNKNOWN = 0
    MATCH = 1
    CONFLICT = 2
    OCCLUDED = 3


@dataclass
class Prediction:
    depth: np.ndarray
    sigma: np.ndarray
    stable: np.ndarray
    feature: np.ndarray
    covered: np.ndarray


def classify(measured, prediction, trust, cfg=CONFIG):
    """Missing target samples give no conflict. A shadowed return is censored."""
    gap = measured - prediction.depth
    tolerance = np.maximum(cfg["beam_abs_gate_m"], 2 * prediction.sigma)
    valid = (np.isfinite(measured) & (measured > 0) & prediction.stable &
             prediction.covered & np.isfinite(prediction.depth))
    state = np.full(len(measured), State.UNKNOWN, np.int8)
    state[valid & (abs(gap) <= tolerance)] = State.MATCH
    state[valid & (gap < -tolerance)] = State.OCCLUDED
    # Positive contradiction needs the observed ray and a verified occupied
    # preceding surface. An uncertain/censored map prefix remains UNKNOWN.
    state[valid & trust & (gap > tolerance + cfg["conflict_extra_m"])] = State.CONFLICT
    return state, gap


def costs(measured, predicted, state, residual, fine, cfg=CONFIG):
    known = (state == State.MATCH) | (state == State.CONFLICT)
    gap = measured - predicted.depth
    cap = cfg["geometry_clip_m"]
    residual = np.where(fine & np.isfinite(residual), residual, gap)
    viscap = np.where(state == State.CONFLICT, 1., np.minimum((residual/cap)**2, 1))
    sigma = np.maximum(np.where(known, predicted.sigma, cfg["beam_sigma_m"]), cfg["beam_sigma_m"])
    beam_gap = np.where(known, gap, 0.)
    # Hit + uniform outlier density. Normalize log cost by the range-specific
    # span from on-surface hit to pure outlier before comparing to the plane arm.
    max_range = 12.
    uniform = .10/max_range
    gaussian_peak = .90 / (np.sqrt(2*np.pi)*sigma)
    mixture = uniform + gaussian_peak * np.exp(-.5*(beam_gap/sigma)**2)
    beam_cost = np.log((gaussian_peak+uniform)/mixture) / np.log1p(gaussian_peak/uniform)
    blend = .5 * (viscap+beam_cost)
    return known, {"V2":viscap, "V3":beam_cost, "V5":blend}


def log_block_support(source, masks, cost, ids, cfg=CONFIG):
    """Pairwise same-ID comparison. Unsupported pairs cannot elect a winner."""
    labels = blocks(source, cfg["block_m"])
    scores = np.where(masks, cost, .5)
    n = len(ids)
    wins = np.zeros(n, int)
    comparisons = []
    for a in range(n):
        for b in range(a+1,n):
            both = masks[a] & masks[b]
            count = int(both.sum())
            usable = count >= max(cfg["min_comparable"], int(cfg["min_support_fraction"]*max(masks[a].sum(), masks[b].sum())))
            delta = cost[b,both]-cost[a,both]
            if count:
                lab = labels[both]
                counts = np.bincount(lab)
                use = counts>=2
                mean = np.bincount(lab,weights=delta)[use]/counts[use]
            else:
                mean = np.empty(0)
            enough = usable and len(mean)>=cfg["min_independent_blocks"]
            margin = cfg["minimum_block_mean_gain"]
            positive = int((mean>margin).sum())
            negative = int((mean<-margin).sum())
            signed = float(np.mean(mean)) if len(mean) else 0.
            # Correlated returns count once per spatial group. Require
            # spatial agreement and prefer abstention on weak or mixed evidence.
            gate = cfg["min_independent_blocks"]
            direction = 0
            if enough and signed > margin and positive >= gate and negative == 0:
                direction = 1
            elif enough and signed < -margin and negative >= gate and positive == 0:
                direction = -1
            if direction:
                wins[a if direction==1 else b] += 1
            comparisons.append(dict(a=ids[a], b=ids[b], common=count, blocks=len(mean),
                                    gain_a=signed, favorable_a=positive, favorable_b=negative,
                                    preference=direction))
    winners = np.flatnonzero(wins==n-1) if n>1 else np.empty(0,int)
    return scores.mean(1), wins, int(winners[0]) if len(winners)==1 else None, comparisons


class PointMap:
    """Finite surfels inferred from a point-only map. Prefix coverage is unverified."""
    def __init__(self, points, cfg=CONFIG):
        self.points = np.asarray(points, dtype=float)
        self.cfg = cfg

    def cast(self, origins, rays, measured):
        # Angular index anchored at mean origin. Each actual intersection
        # uses that beam's individual origin (including LiDAR lever motion).
        center = np.mean(origins,axis=0)
        v = self.points-center
        length = np.linalg.norm(v,axis=1)
        # Include foreground surfaces instead of restricting by endpoint range.
        keep = (length>.25)&(length<min(15., measured.max()+.7))
        xyz = self.points[keep]
        if len(xyz)<12:
            return Prediction(np.full(len(rays), np.nan), np.full(len(rays),np.inf),
                              *(np.zeros(len(rays),bool) for _ in range(3)))
        search = cKDTree(v[keep]/length[keep,None])
        k = min(24,len(xyz))
        angular, near = search.query(rays, k=k)
        cart = cKDTree(xyz)
        near_mask = angular<.042
        # Inspect at most three depth-separated bands near the ray.
        depths = np.einsum("nki,ni->nk",xyz[near]-origins[:,None,:],rays)
        active = near_mask & (depths>.25)&(depths<measured[:,None]+.70)
        rad = self.cfg["beam_plane_support_radius_m"]
        best = np.full(len(rays),np.inf)
        sigma = np.full(len(rays),np.inf)
        feature = np.zeros(len(rays),bool)
        lower_depth = np.full(len(rays),.25)
        for _ in range(3):
            allowed = active & (depths>=lower_depth[:,None])
            sel = np.argmin(np.where(allowed,depths,np.inf), axis=1)
            beam = np.flatnonzero(allowed.any(1)&~np.isfinite(best))
            if not len(beam):
                break
            chosen = xyz[near[beam,sel[beam]]]
            lower_depth[beam] = depths[beam,sel[beam]]+.075
            dis, ix = cart.query(chosen,k=min(26,len(xyz)),distance_upper_bound=rad)
            sample = np.isfinite(dis)
            cloud = xyz[np.where(sample,ix,0)]
            count = sample.sum(1)
            mean = np.einsum("bki,bk->bi",cloud,sample)/np.maximum(count,1)[:,None]
            diff = (cloud-mean[:,None,:])*sample[:,:,None]
            cov = diff.transpose(0,2,1)@diff/np.maximum(count,1)[:,None,None]
            eig,U = np.linalg.eigh(cov)
            normal = U[:,:,0]
            incidence = np.einsum("ij,ij->i",rays[beam],normal)
            expected = np.einsum("ij,ij->i",mean-origins[beam],normal)/np.where(abs(incidence)>.25,incidence,np.nan)
            hit = origins[beam]+expected[:,None]*rays[beam]
            # Check finite observed footprint on both tangent axes, plus
            # proximity to an actual return. No interpolation across holes.
            local = np.einsum("bki,bij->bkj",cloud-hit[:,None,:],U[:,:,1:])
            lo = np.min(np.where(sample[:,:,None],local,np.inf),axis=1)
            hi = np.max(np.where(sample[:,:,None],local,-np.inf),axis=1)
            proximity = cart.query(hit[np.isfinite(hit).all(1)])[0]
            nearest = np.full(len(beam),np.inf)
            nearest[np.isfinite(hit).all(1)] = proximity
            rough = np.sqrt(np.maximum(eig[:,0],0))
            use = ((count>=6)&(rough<=.018)&(eig[:,1]>.00008)&(expected>.25)&
                   (expected<measured[beam]+.7)&(nearest<=.041)&(lo<-.003).all(1)&(hi>.003).all(1))
            idx = beam[use]
            best[idx] = expected[use]
            sigma[idx] = .025+rough[use]/abs(incidence[use])
        good = np.isfinite(best)
        return Prediction(best,sigma,good,feature,good)
