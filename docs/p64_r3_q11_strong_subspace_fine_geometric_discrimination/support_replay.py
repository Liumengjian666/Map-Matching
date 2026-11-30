"""Post-V1 controlled comparisons for candidate support and spatial sampling."""
import argparse
import json
from pathlib import Path
from time import perf_counter

import numpy as np
from scipy.spatial import cKDTree

from assets import HERE, matrix, public_cases, read_pcd, rows, synthetic, write
from core import blocks, quota_random, rows_at_source, transform, voxel
from geometry import Geometry, variants
from run import digest


def main(fixed, out):
    out.mkdir(exist_ok=True, parents=True)
    cfg = json.loads((HERE/"protocol.json").read_text())
    stored = json.loads((fixed/"seal.json").read_text())
    assert digest(fixed/"WEAK_SUBSPACE_HYPOTHESIS_GENERATION.csv") == stored["tables"]["WEAK_SUBSPACE_HYPOTHESIS_GENERATION.csv"]
    cases = list(public_cases(cfg)) + [synthetic(out, x, cfg["random_seed"]) for x in (True, False)]
    data = rows(fixed/"WEAK_SUBSPACE_HYPOTHESIS_GENERATION.csv")
    diagnostics = rows(fixed/"DEGENERACY_EVENT_MANIFEST.csv")
    ranking, attr, receipts = [], [], []
    for case in cases:
        tic = perf_counter()
        name = case.name
        g = [r for r in data if r["case"] == name and r["arm"] == "H1" and r["qualified"] == "True"]
        if len(g) < 2:
            continue
        poses = np.array([matrix(r["pose"]) for r in g])
        p = read_pcd(case.scan)
        loc = transform(p, case.origin)
        map_xyz = read_pcd(case.fine_map)
        margin = 1.6 + np.linalg.norm(p, axis=1).max()*.12
        mask = ((map_xyz >= loc.min(0)-margin) & (map_xyz <= loc.max(0)+margin)).all(1)
        geo = Geometry(map_xyz[mask])
        source = Geometry(p).describe(np.arange(len(p)))
        bundle = variants(p, source, geo, poses, case.origin, cfg["geometry_correspondence_m"])
        fine = bundle["masks"]["F2"]
        common = bundle["masks"]["FULL"].all(0)
        fine_common = fine.all(0)
        source_only = common & source["fine"]
        arm_base = dict(case=name, stable_source_points=int(source["fine"].sum()),
                        full_common=int(common.sum()), source_proposals_common_surface=int(source_only.sum()),
                        fine_common=int(fine_common.sum()), pairs_at_middle=int(fine[len(g)//2].sum()))
        if name == "Control_detail":
            # Synthetic construction labels are used solely for forensic measurement.
            truth = (p[:, 1] >= 1.214) & (p[:, 1] < 1.293)
            arm_base.update(known_protrusion_source_count=int(truth.sum()),
                            known_protrusions_full_common=int((truth & common).sum()),
                            known_protrusions_in_F2_all=int((truth & fine_common).sum()),
                            known_protrusions_in_F2_union=int((truth & fine.any(0)).sum()))
        attr.append(arm_base)
        labs = blocks(p, cfg["spatial_block_m"])
        clip = cfg["geometry_clip_m"]
        score = np.minimum(bundle["residual"]**2, clip**2)
        d = next(r for r in diagnostics if r["case"] == name)
        w = np.fromstring(d["axis_scaled"], sep=";")
        # Reuse the original weak mask: recompute its features at the archived chart origin.
        from run import geometry_pairs
        normals, support = geometry_pairs(p, geo, case.origin, cfg["geometry_correspondence_m"])
        J = rows_at_source(p, normals, case.origin, cfg["geometry_scale_m_per_rad"])
        score_weak = (J @ w)**2 * support
        base_weak = np.argsort(-score_weak, kind="stable")[:len(p)//2]
        base_voxel = voxel(p, len(p)//2)
        fweak = np.intersect1d(np.flatnonzero(fine_common), base_weak)
        fvox = np.intersect1d(np.flatnonzero(fine_common), base_voxel)
        n = min(len(fweak),len(fvox))
        fweak = fweak[:n]
        ids = np.flatnonzero(fine_common)
        rng = np.random.default_rng(cfg["random_seed"])
        if len(fweak):
            rnd = ids[quota_random(labs[ids], np.searchsorted(ids,fweak),rng)]
        else:
            rnd = fweak
        proposals = np.flatnonzero(source_only)
        # Preserve identical source observations. An absent target feature is assigned
        # one fixed cap only on source IDs with a nearby surface at every candidate.
        missing = np.where(fine, score, clip**2)
        map_fine = bundle["ids"][bundle["desc"]["fine"]]
        if len(map_fine):
            index_tree = cKDTree(geo.xyz[map_fine])
            # Mature nearest-feature distance, orthogonal to the current point-plane objective.
            knn = np.stack([index_tree.query(transform(p[proposals], t))[0] for t in poses])
        else:
            knn = np.full((len(g), len(proposals)), clip)
        arms = [("F2_COMMON",ids,score[:,ids]),
                ("F2_EQ_POINT_VOXEL",fvox[:n],score[:,fvox[:n]]),
                ("F2_EQ_POINT_WEAK",fweak,score[:,fweak]),
                ("F2_EQ_SPATIAL_RANDOM",rnd,score[:,rnd]),
                ("F2_COMMON_SURFACE_CAPPED",proposals,missing[:,proposals]),
                ("F2_COMMON_SURFACE_FEATURE_DISTANCE",proposals,np.minimum(knn**2,clip**2))]
        for arm, samples, values in arms:
            if len(samples)<cfg["geometry_min_shared"] or len(set(labs[samples]))<cfg["geometry_min_blocks"]:
                ranking.append(dict(case=name, arm=arm, status="INSUFFICIENT", mask_points=len(samples)))
                continue
            costs = values.mean(1)
            for rank, k in enumerate(np.argsort(costs,kind="stable"),1):
                ranking.append(dict(case=name, arm=arm, status="RANKED", rank=rank,
                                    u=g[k]["u"], pose=g[k]["pose"], mask_points=len(samples),
                                    cost=costs[k], source_blocks=len(set(labs[samples]))))
        receipts.append(dict(case=name, stage="PAIRED_SUPPORT_DIAGNOSTIC_WITH_REEXTRACTION",
                             elapsed_s=perf_counter()-tic))
    write(out/"SUPPORT_INTERSECTION_FORENSICS.csv",attr)
    write(out/"SUPPORT_FACTORIAL_BLIND.csv",ranking)
    write(out/"SUPPORT_RUNTIME.csv",receipts)
    (out/"support_sha256.txt").write_text(digest(out/"SUPPORT_FACTORIAL_BLIND.csv")+"\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("fixed",type=Path)
    parser.add_argument("output",type=Path)
    args=parser.parse_args()
    main(args.fixed,args.output)
