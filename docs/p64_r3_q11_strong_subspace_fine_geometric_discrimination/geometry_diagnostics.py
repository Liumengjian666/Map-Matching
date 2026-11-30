"""Observed point-cloud neighborhood and causal accumulation audits."""
import argparse
from pathlib import Path
from time import perf_counter

import numpy as np
from scipy.spatial import cKDTree

from assets import Q8, Q10B, R1, matrix, pcd, read_pcd, rows, vector, write
from core import rows_at_source, transform
from geometry import Geometry


def keep_voxel(x, res):
    _, pick = np.unique(np.floor(x/res), axis=0, return_index=True)
    return x[np.sort(pick)]


def original_relief(points, query, normal, tree):
    r, nn = tree.query(query, k=90)
    use = (r >= .12) & (r <= .30)
    count = use.sum(1)
    cloud = points[nn]
    center = (use[:, :, None] * cloud).sum(1) / np.maximum(count, 1)[:, None]
    diff = cloud-center[:, None]
    cov = (diff*use[:,:,None]).transpose(0,2,1) @ diff / np.maximum(count-1, 1)[:,None,None]
    eig, vec = np.linalg.eigh(cov)
    angle = abs(np.einsum("ij,ij->i", normal, vec[:,:,0]))
    h = abs(np.einsum("ij,ij->i", query-center, vec[:,:,0]))
    gates = (count >= 12, eig[:,1] > .001, eig[:,0] <= .0025*eig[:,2], angle >= .85, h >= .055, h <= .18)
    return dict(ndata=len(query), cap90_inside_30cm=int((r[:, -1] < .30).sum()),
                after_rings=np.cumprod(np.stack(gates), axis=0).sum(1))


def hilti(out):
    data = {int(x["frame"]): x for x in rows(Q10B/"FIRST_FAILURE_DATA_FLOW.csv")}
    prior = read_pcd(R1/"full_map/products/geometry_map.pcd")
    result = []
    for frame in (45, 55):
        current_anchor = matrix(data[frame]["t_pred"])
        inverse_anchor = np.linalg.inv(current_anchor)
        here = current_anchor[:3,3]
        local = prior[np.linalg.norm(prior-here, axis=1) < 9.]
        target = Geometry(local)
        scans = {}
        for f in range(frame-19, frame+1):
            xyz = read_pcd(R1/f"qualified/input_full/scan_{f:04d}.pcd")
            dist = np.linalg.norm(xyz, axis=1)
            xyz = xyz[(dist > .4) & (dist < 8.)]
            causal_state = current_anchor if f == frame else matrix(data[f]["t_post"])
            scans[f] = transform(xyz, inverse_anchor @ causal_state)
        detail = {}
        for n in (1,5,20):
            tick = perf_counter()
            query = keep_voxel(np.concatenate([scans[f] for f in range(frame-n+1, frame+1)]), .055)
            feature = Geometry(query).describe(np.arange(len(query)))
            world = transform(query, current_anchor)
            d, nn = target.tree.query(world)
            keep = (d<=.22)
            unique, back = np.unique(nn[keep], return_inverse=True)
            hypothesis = target.describe(unique)
            normals = hypothesis["normal"][back]
            shared = np.zeros(len(query), dtype=bool)
            a = feature["normal"][keep] @ current_anchor[:3,:3].T
            shared[keep] = feature["fine"][keep] & hypothesis["fine"][back] & (abs(np.sum(a*normals, axis=1)) >= .80)
            cascade = original_relief(local, local[unique], hypothesis["normal"], target.tree)
            support = world[shared]
            detail[n] = support
            result.append(dict(case=f"Hilti_{frame}", submap=f"CAUSAL_{n}", input_points=len(query),
                               source_fine_proposals=feature["fine"].sum(), map_candidates=len(unique),
                               candidate_pair_support=len(support), old_associated_ring_counts=vector(cascade["after_rings"]),
                               old_k90_inside_30cm=cascade["cap90_inside_30cm"],
                               current_only_overlap_5cm=(int((cKDTree(support).query(detail[1])[0] < .05).sum())
                                                         if len(support) and len(detail[1]) else 0),
                               elapsed_s=perf_counter()-tick))
            if len(support):
                pcd(out/"visuals"/f"Hilti_{frame}_causal{n}_pca_pairs.pcd", support)
    write(out/"CAUSAL_LOCAL_SUBMAP_DIAGNOSTIC.csv", result)


def geode(out):
    result = []
    for n in ("G1","G2","G3"):
        case = Q8/"inputs"/n
        path = sorted(case.glob("scan_*.pcd"))
        for i in (0,17,35):
            xyz = keep_voxel(read_pcd(path[i]), .055)
            r = np.linalg.norm(xyz, axis=1)
            xyz = xyz[(r >= .4)&(r <= 15.)]
            desc = Geometry(xyz).describe(np.arange(len(xyz)))
            normal = desc["normal"][desc["valid"]]
            j = rows_at_source(xyz[desc["valid"]], normal, np.eye(4), 5.)
            eig, U = np.linalg.eigh(normal.T @ normal)
            joint = np.linalg.eigvalsh(j.T @ j)
            anchor = U[:,0]
            result.append(dict(case=n, scan=path[i].name, points=len(xyz), valid=len(j), fine=desc["fine"].sum(),
                               weakest_axis_sensor=vector(anchor), translation_spectrum=vector(eig),
                               scaled_spectrum=vector(joint), weakest_translation_over_trace=eig[0]/sum(eig),
                               category="A_GEOMETRY_DIAGNOSTIC_WITHOUT_QUALIFIED_PRIOR"))
            if i==17:
                pcd(out/"visuals"/f"GEODE_{n}_scan.pcd", xyz)
                if desc["fine"].any():
                    pcd(out/"visuals"/f"GEODE_{n}_structure_proposals.pcd", xyz[desc["fine"]])
    write(out/"GEODE_PHYSICAL_DEGENERACY_DIAGNOSTIC.csv", result)


if __name__ == "__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("output",type=Path)
    args=parser.parse_args()
    (args.output/"visuals").mkdir(parents=True, exist_ok=True)
    hilti(args.output)
    geode(args.output)
